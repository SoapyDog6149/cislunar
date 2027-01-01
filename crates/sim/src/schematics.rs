//! Parametric per-craft schematic schema, orthogonal Manhattan router, auto-generator,
//! structural/bind validator, and SVG/JSON audit exporter.
//!
//! Purely declarative — contains zero simulation physics and zero GUI dependencies so both
//! `crates/ui` and `crates/assets-tooling` (`inspect_craft`) share one source of truth.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

use crate::craft::{CraftPackage, PowerSourceDef};
use crate::systems::hardware::HardwareGraphState;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SchematicDomain {
    Prop,
    Elec,
    Bus,
    Comm,
}

impl SchematicDomain {
    pub const ALL: [SchematicDomain; 4] = [
        SchematicDomain::Prop,
        SchematicDomain::Elec,
        SchematicDomain::Bus,
        SchematicDomain::Comm,
    ];

    pub const fn code(self) -> &'static str {
        match self {
            SchematicDomain::Prop => "PROP",
            SchematicDomain::Elec => "ELEC",
            SchematicDomain::Bus => "BUS",
            SchematicDomain::Comm => "COMM",
        }
    }

    pub const fn slug(self) -> &'static str {
        match self {
            SchematicDomain::Prop => "prop",
            SchematicDomain::Elec => "elec",
            SchematicDomain::Bus => "bus",
            SchematicDomain::Comm => "comm",
        }
    }
}

/// Standardized ISA-5.1 / ISO 14617 / IEEE 315 / IEC 60617 / Avionics / RF symbol types.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SymbolKind {
    // Fluid / P&ID (ISA-5.1 / ISO 14617)
    CryoTank,
    Copv,
    ValveSolenoid,
    ValveMotor,
    ValveLatch,
    ValvePyro,
    CheckValve,
    PressureRegulator,
    ReliefValvePrv,
    BurstDisc,
    Filter,
    HeatExchanger,
    RocketEngine,
    RcsQuad,
    InstrumentBubble,
    VentPort,
    // Electrical SLD (IEEE 315 / IEC 60617)
    PvArray,
    MpptConverter,
    BatteryStack,
    Contactor,
    Busbar,
    DcDcConverter,
    SspcFuse,
    BreakerSwitch,
    GroundReturn,
    // Avionics / Bus / Pyro / RF
    FccHost,
    BusTrunk,
    ActuatorMotor,
    PyroBank,
    PyroSquib,
    AdcClock,
    Transducer,
    RfTransceiver,
    RfAmpSspa,
    RfSwitch,
    Waveguide,
    AntennaDish,
    AntennaOmni,
    GroundStation,
}

impl SymbolKind {
    /// Symbols whose primary label renders inside their bounding box (checked for internal fit).
    pub const fn is_boxed_label(self) -> bool {
        matches!(
            self,
            SymbolKind::CryoTank
                | SymbolKind::Copv
                | SymbolKind::MpptConverter
                | SymbolKind::BatteryStack
                | SymbolKind::Busbar
                | SymbolKind::DcDcConverter
                | SymbolKind::FccHost
                | SymbolKind::BusTrunk
                | SymbolKind::ActuatorMotor
                | SymbolKind::PyroBank
                | SymbolKind::AdcClock
                | SymbolKind::RfTransceiver
                | SymbolKind::RfAmpSspa
                | SymbolKind::GroundStation
        )
    }

    pub const fn legend_label(self) -> &'static str {
        match self {
            SymbolKind::CryoTank => "CRYO TANK",
            SymbolKind::Copv => "COPV",
            SymbolKind::ValveSolenoid => "SOL VLV",
            SymbolKind::ValveMotor => "MTR VLV",
            SymbolKind::ValveLatch => "LTCH VLV",
            SymbolKind::ValvePyro => "PYRO VLV",
            SymbolKind::CheckValve => "CHK VLV",
            SymbolKind::PressureRegulator => "PCV/REG",
            SymbolKind::ReliefValvePrv => "PRV",
            SymbolKind::BurstDisc => "BURST DSC",
            SymbolKind::Filter => "FILTER",
            SymbolKind::HeatExchanger => "HX COIL",
            SymbolKind::RocketEngine => "ENG BELL",
            SymbolKind::RcsQuad => "RCS QUAD",
            SymbolKind::InstrumentBubble => "ISA BBL",
            SymbolKind::VentPort => "VENT OVB",
            SymbolKind::PvArray => "PV ARRAY",
            SymbolKind::MpptConverter => "MPPT/BCR",
            SymbolKind::BatteryStack => "BATT BMS",
            SymbolKind::Contactor => "CNTCTR",
            SymbolKind::Busbar => "BUSBAR",
            SymbolKind::DcDcConverter => "DC-DC",
            SymbolKind::SspcFuse => "SSPC/FUSE",
            SymbolKind::BreakerSwitch => "CB/PDU",
            SymbolKind::GroundReturn => "GND RTN",
            SymbolKind::FccHost => "FCC/OBC",
            SymbolKind::BusTrunk => "BUS TRNK",
            SymbolKind::ActuatorMotor => "ACT DRV",
            SymbolKind::PyroBank => "PYRO CAP",
            SymbolKind::PyroSquib => "SQUIB",
            SymbolKind::AdcClock => "ADC/CLK",
            SymbolKind::Transducer => "XDCR",
            SymbolKind::RfTransceiver => "RF TX/RX",
            SymbolKind::RfAmpSspa => "SSPA/LNA",
            SymbolKind::RfSwitch => "RF SW",
            SymbolKind::Waveguide => "WVGUIDE",
            SymbolKind::AntennaDish => "HGA DISH",
            SymbolKind::AntennaOmni => "LGA OMNI",
            SymbolKind::GroundStation => "DSN STA",
        }
    }
}

/// Colorblind-safe line-class taxonomy (paired with stroke weight, dash pattern & inline tag).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LineClass {
    Lox,
    Lch4,
    #[serde(rename = "ghe", alias = "g_he")]
    GHe,
    Vent,
    Signal,
    Pwr28v,
    Pwr12v,
    Pwr5v,
    Pwr3v3,
    Pwr15v,
    DataCan,
    DataSpw,
    DataI2c,
    DataSpi,
    DataRs422,
    DataTsn,
    RfCoax,
    RfBeam,
    Pyro,
}

impl LineClass {
    pub const fn tag(self) -> &'static str {
        match self {
            LineClass::Lox => "LOX",
            LineClass::Lch4 => "CH4",
            LineClass::GHe => "GHe",
            LineClass::Vent => "VENT",
            LineClass::Signal => "SIG",
            LineClass::Pwr28v => "28V",
            LineClass::Pwr12v => "12V",
            LineClass::Pwr5v => "5V",
            LineClass::Pwr3v3 => "3.3V",
            LineClass::Pwr15v => "±15V",
            LineClass::DataCan => "CAN",
            LineClass::DataSpw => "SpW",
            LineClass::DataI2c => "I2C",
            LineClass::DataSpi => "SPI",
            LineClass::DataRs422 => "422",
            LineClass::DataTsn => "TSN",
            LineClass::RfCoax => "RF",
            LineClass::RfBeam => "LINK",
            LineClass::Pyro => "PYRO",
        }
    }

    pub const fn stroke_hex(self) -> &'static str {
        match self {
            LineClass::Lox => "#56CCF2",
            LineClass::Lch4 => "#45C486",
            LineClass::GHe => "#A8B5C4",
            LineClass::Vent => "#8594A6",
            LineClass::Signal => "#8594A6",
            LineClass::Pwr28v => "#84A2C2",
            LineClass::Pwr12v => "#56CCF2",
            LineClass::Pwr5v => "#45C486",
            LineClass::Pwr3v3 => "#A8B5C4",
            LineClass::Pwr15v => "#7FA4BA",
            LineClass::DataCan => "#6CB2D6",
            LineClass::DataSpw => "#E6ECF2",
            LineClass::DataI2c => "#7092B6",
            LineClass::DataSpi => "#6AB88E",
            LineClass::DataRs422 => "#8594A6",
            LineClass::DataTsn => "#56CCF2",
            LineClass::RfCoax => "#A8B5C4",
            LineClass::RfBeam => "#56CCF2",
            LineClass::Pyro => "#F2B632",
        }
    }

    pub const fn dash_svg(self) -> Option<&'static str> {
        match self {
            LineClass::Signal => Some("3,2"),
            LineClass::Vent => Some("5,3"),
            LineClass::RfBeam => Some("6,3"),
            LineClass::DataI2c => Some("4,2"),
            LineClass::DataRs422 => Some("6,2,2,2"),
            _ => None,
        }
    }
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct SchematicMeta {
    #[serde(default)]
    pub craft_id: String,
    #[serde(default = "default_rev")]
    pub rev: String,
    #[serde(default)]
    pub title: String,
    #[serde(default)]
    pub inherit: Option<String>,
}

fn default_rev() -> String {
    "A".to_owned()
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct SwimlaneDef {
    pub label: String,
    pub rect: [f32; 4], // [x, y, w, h]
    #[serde(default)]
    pub layer: String,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SchematicNodeDef {
    pub id: String,
    pub label: String,
    pub symbol: SymbolKind,
    pub grid_pos: [f32; 2], // top-left center offset in canvas coords
    #[serde(default = "default_node_size")]
    pub size: [f32; 2],
    #[serde(default)]
    pub orient: u16, // 0, 90, 180, 270
    pub bind: String,
    #[serde(default = "default_layer_all")]
    pub layer: String,
    #[serde(default)]
    pub hardpoint_id: Option<String>,
    #[serde(default)]
    pub control: Option<String>,
    #[serde(default)]
    pub hazard_guarded: bool,
    #[serde(default)]
    pub params: BTreeMap<String, String>,
}

fn default_node_size() -> [f32; 2] {
    [40.0, 24.0]
}

fn default_layer_all() -> String {
    "ALL".to_owned()
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SchematicEdgeDef {
    pub id: String,
    pub from: String,
    pub to: String,
    pub line_class: LineClass,
    #[serde(default)]
    pub waypoints: Vec<[f32; 2]>,
    #[serde(default)]
    pub bind_flow: Option<String>,
    #[serde(default)]
    pub bind_status: Option<String>,
    #[serde(default)]
    pub arrow: bool,
    #[serde(default = "default_layer_all")]
    pub layer: String,
    #[serde(default)]
    pub tag: Option<String>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct SchematicSection {
    #[serde(default)]
    pub title: String,
    #[serde(default = "default_canvas_size")]
    pub canvas_size: [f32; 2],
    #[serde(default = "default_grid_step")]
    pub grid_step: f32,
    #[serde(default)]
    pub swimlanes: Vec<SwimlaneDef>,
    #[serde(default)]
    pub nodes: Vec<SchematicNodeDef>,
    #[serde(default)]
    pub edges: Vec<SchematicEdgeDef>,
    #[serde(default)]
    pub layers: Vec<String>,
}

fn default_canvas_size() -> [f32; 2] {
    [760.0, 440.0]
}

fn default_grid_step() -> f32 {
    10.0
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct SchematicFile {
    #[serde(default = "default_schema_v1")]
    pub schema_version: u32,
    #[serde(default)]
    pub meta: SchematicMeta,
    #[serde(default)]
    pub prop: Option<SchematicSection>,
    #[serde(default)]
    pub elec: Option<SchematicSection>,
    #[serde(default)]
    pub bus: Option<SchematicSection>,
    #[serde(default)]
    pub comm: Option<SchematicSection>,
}

fn default_schema_v1() -> u32 {
    1
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SchematicSource {
    CustomFile(PathBuf),
    InheritedFile { child: PathBuf, parent: PathBuf },
    AutoGenerated,
}

impl SchematicSource {
    pub fn short_label(&self) -> &'static str {
        match self {
            SchematicSource::CustomFile(_) => "CUSTOM: schematics.toml",
            SchematicSource::InheritedFile { .. } => "INHERIT: schematics.toml",
            SchematicSource::AutoGenerated => "AUTO-GEN",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PortSide {
    North,
    South,
    East,
    West,
    Center,
}

#[derive(Clone, Copy, Debug)]
pub struct CrossingHop {
    pub seg_idx: usize,
    pub center: [f32; 2],
    pub radius: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct JunctionDot {
    pub pos: [f32; 2],
    pub line_class: LineClass,
    pub edge_idx: usize,
}

#[derive(Clone, Debug)]
pub struct CompiledNode {
    pub def: SchematicNodeDef,
    /// `[x_min, y_min, x_max, y_max]`
    pub rect: [f32; 4],
    pub upstream_edges: Vec<usize>,
    pub downstream_edges: Vec<usize>,
}

#[derive(Clone, Debug)]
pub struct CompiledEdge {
    pub def: SchematicEdgeDef,
    pub from_node_idx: Option<usize>,
    pub to_node_idx: Option<usize>,
    pub from_port_pos: [f32; 2],
    pub to_port_pos: [f32; 2],
    pub segments: Vec<([f32; 2], [f32; 2])>,
    pub hops: Vec<CrossingHop>,
}

#[derive(Clone, Debug)]
pub struct CompiledDiagram {
    pub domain: SchematicDomain,
    pub title: String,
    pub canvas_size: [f32; 2],
    pub grid_step: f32,
    pub swimlanes: Vec<SwimlaneDef>,
    pub layers: Vec<String>,
    pub nodes: Vec<CompiledNode>,
    pub edges: Vec<CompiledEdge>,
    pub junctions: Vec<JunctionDot>,
}

impl CompiledDiagram {
    pub fn find_node_idx(&self, id: &str) -> Option<usize> {
        self.nodes.iter().position(|n| n.def.id == id)
    }

    pub fn total_hops(&self) -> usize {
        self.edges.iter().map(|e| e.hops.len()).sum()
    }
}

#[derive(Clone, Debug)]
pub struct CraftSchematics {
    pub craft_id: String,
    pub rev: String,
    pub source: SchematicSource,
    pub prop: CompiledDiagram,
    pub elec: CompiledDiagram,
    pub bus: CompiledDiagram,
    pub comm: CompiledDiagram,
}

impl CraftSchematics {
    pub fn diagram(&self, domain: SchematicDomain) -> &CompiledDiagram {
        match domain {
            SchematicDomain::Prop => &self.prop,
            SchematicDomain::Elec => &self.elec,
            SchematicDomain::Bus => &self.bus,
            SchematicDomain::Comm => &self.comm,
        }
    }
}

#[derive(Clone, Debug, Default, Serialize)]
pub struct DomainValidationStats {
    pub domain: String,
    pub nodes: usize,
    pub edges: usize,
    pub hops: usize,
    pub junctions: usize,
    pub overlaps: usize,
    pub dead_binds: usize,
    pub dangling_ports: usize,
    pub diagonal_edges: usize,
    pub text_clips: usize,
    pub orphans: usize,
    pub unhopped_crossings: usize,
}

#[derive(Clone, Debug, Default, Serialize)]
pub struct SchematicValidationReport {
    pub craft_id: String,
    pub source: String,
    pub domains: Vec<DomainValidationStats>,
    pub errors: Vec<String>,
    pub warnings: Vec<String>,
}

impl SchematicValidationReport {
    pub fn is_ok(&self) -> bool {
        self.errors.is_empty()
    }
}

// ---------------------------------------------------------------------------
// Port parsing & orthogonal Manhattan router
// ---------------------------------------------------------------------------

pub fn parse_port(spec: &str) -> Option<(&str, PortSide, f32)> {
    let (node, port_str) = spec.split_once(':')?;
    let (base, frac) = if let Some((b, f_s)) = port_str.split_once('@') {
        let f = f_s.parse::<f32>().ok()?.clamp(0.02, 0.98);
        (b, f)
    } else if let Some((b, idx_s)) = port_str.split_once('.') {
        let i = idx_s.parse::<f32>().ok()?;
        let f = ((i + 1.0) / 8.0).clamp(0.08, 0.92);
        (b, f)
    } else {
        (port_str, 0.5)
    };
    let side = match base.trim().to_ascii_lowercase().as_str() {
        "n" | "north" | "top" => PortSide::North,
        "s" | "south" | "bot" | "bottom" => PortSide::South,
        "e" | "east" | "right" => PortSide::East,
        "w" | "west" | "left" => PortSide::West,
        "c" | "center" => PortSide::Center,
        _ => return None,
    };
    Some((node.trim(), side, frac))
}

fn port_world_pos(rect: [f32; 4], side: PortSide, frac: f32) -> [f32; 2] {
    let [x0, y0, x1, y1] = rect;
    let w = x1 - x0;
    let h = y1 - y0;
    match side {
        PortSide::North => [x0 + w * frac, y0],
        PortSide::South => [x0 + w * frac, y1],
        PortSide::East => [x1, y0 + h * frac],
        PortSide::West => [x0, y0 + h * frac],
        PortSide::Center => [0.5 * (x0 + x1), 0.5 * (y0 + y1)],
    }
}

fn is_horiz(seg: ([f32; 2], [f32; 2])) -> bool {
    (seg.0[1] - seg.1[1]).abs() < 0.05 && (seg.0[0] - seg.1[0]).abs() >= 0.05
}

fn is_vert(seg: ([f32; 2], [f32; 2])) -> bool {
    (seg.0[0] - seg.1[0]).abs() < 0.05 && (seg.0[1] - seg.1[1]).abs() >= 0.05
}

fn route_orthogonal_auto(
    a: [f32; 2],
    side_a: PortSide,
    b: [f32; 2],
    side_b: PortSide,
) -> Vec<([f32; 2], [f32; 2])> {
    if (a[0] - b[0]).abs() < 0.05 || (a[1] - b[1]).abs() < 0.05 {
        return vec![(a, b)];
    }
    let a_vert = matches!(side_a, PortSide::North | PortSide::South);
    let b_vert = matches!(side_b, PortSide::North | PortSide::South);
    match (a_vert, b_vert) {
        (true, true) => {
            let mid_y = 0.5 * (a[1] + b[1]);
            vec![(a, [a[0], mid_y]), ([a[0], mid_y], [b[0], mid_y]), ([b[0], mid_y], b)]
        }
        (false, false) => {
            let mid_x = 0.5 * (a[0] + b[0]);
            vec![(a, [mid_x, a[1]]), ([mid_x, a[1]], [mid_x, b[1]]), ([mid_x, b[1]], b)]
        }
        (true, false) => {
            // Leave vertically, enter horizontally
            let corner = [a[0], b[1]];
            vec![(a, corner), (corner, b)]
        }
        (false, true) => {
            // Leave horizontally, enter vertically
            let corner = [b[0], a[1]];
            vec![(a, corner), (corner, b)]
        }
    }
}

pub fn compile_section(domain: SchematicDomain, sec: &SchematicSection) -> CompiledDiagram {
    let mut nodes: Vec<CompiledNode> = Vec::with_capacity(sec.nodes.len());
    let mut id_map: BTreeMap<String, usize> = BTreeMap::new();
    for (i, nd) in sec.nodes.iter().enumerate() {
        let [x, y] = nd.grid_pos;
        let [w, h] = nd.size;
        id_map.insert(nd.id.clone(), i);
        nodes.push(CompiledNode {
            def: nd.clone(),
            rect: [x, y, x + w, y + h],
            upstream_edges: Vec::new(),
            downstream_edges: Vec::new(),
        });
    }

    let mut edges: Vec<CompiledEdge> = Vec::with_capacity(sec.edges.len());
    for (ei, ed) in sec.edges.iter().enumerate() {
        let from_p = parse_port(&ed.from);
        let to_p = parse_port(&ed.to);
        let (from_idx, sa, fa) = match from_p {
            Some((nid, s, f)) => (id_map.get(nid).copied(), s, f),
            None => (None, PortSide::East, 0.5),
        };
        let (to_idx, sb, fb) = match to_p {
            Some((nid, s, f)) => (id_map.get(nid).copied(), s, f),
            None => (None, PortSide::West, 0.5),
        };
        let a = from_idx
            .map(|i| port_world_pos(nodes[i].rect, sa, fa))
            .unwrap_or([0.0, 0.0]);
        let b = to_idx
            .map(|i| port_world_pos(nodes[i].rect, sb, fb))
            .unwrap_or([0.0, 0.0]);
        if let Some(i) = from_idx {
            nodes[i].downstream_edges.push(ei);
        }
        if let Some(i) = to_idx {
            nodes[i].upstream_edges.push(ei);
        }

        let segments = if ed.waypoints.is_empty() {
            route_orthogonal_auto(a, sa, b, sb)
        } else {
            let mut pts = Vec::with_capacity(ed.waypoints.len() + 2);
            pts.push(a);
            pts.extend_from_slice(&ed.waypoints);
            pts.push(b);
            let mut segs = Vec::with_capacity(pts.len() - 1);
            for w in pts.windows(2) {
                if (w[0][0] - w[1][0]).abs() > 0.01 || (w[0][1] - w[1][1]).abs() > 0.01 {
                    segs.push((w[0], w[1]));
                }
            }
            segs
        };

        edges.push(CompiledEdge {
            def: ed.clone(),
            from_node_idx: from_idx,
            to_node_idx: to_idx,
            from_port_pos: a,
            to_port_pos: b,
            segments,
            hops: Vec::new(),
        });
    }

    // Detect junction dots (endpoints landing on node busbars or on another same-class edge)
    let mut junctions: Vec<JunctionDot> = Vec::new();
    let mut seen_j: BTreeSet<(i32, i32)> = BTreeSet::new();
    let mut push_j = |pos: [f32; 2], lc: LineClass, ei: usize| {
        let key = ((pos[0] * 2.0).round() as i32, (pos[1] * 2.0).round() as i32);
        if seen_j.insert(key) {
            junctions.push(JunctionDot {
                pos,
                line_class: lc,
                edge_idx: ei,
            });
        }
    };

    for (ei, e) in edges.iter().enumerate() {
        // Any tap leaving or entering a Busbar or BusTrunk gets an explicit junction dot.
        if let Some(fi) = e.from_node_idx {
            if matches!(nodes[fi].def.symbol, SymbolKind::Busbar | SymbolKind::BusTrunk) {
                push_j(e.from_port_pos, e.def.line_class, ei);
            }
        }
        if let Some(ti) = e.to_node_idx {
            if matches!(nodes[ti].def.symbol, SymbolKind::Busbar | SymbolKind::BusTrunk) {
                push_j(e.to_port_pos, e.def.line_class, ei);
            }
        }
        // Any T-tee where an edge endpoint touches the interior of another same-class edge.
        for (ej, other) in edges.iter().enumerate() {
            if ei == ej || e.def.line_class != other.def.line_class {
                continue;
            }
            for pt in [e.from_port_pos, e.to_port_pos] {
                for seg in &other.segments {
                    if point_on_segment_interior(pt, *seg, 1.0) {
                        push_j(pt, e.def.line_class, ei);
                    }
                }
            }
        }
    }

    // Also emit junction dot where >= 3 segment endpoints of the same class converge (split tee)
    let mut degree_map: BTreeMap<(i32, i32, u8), (usize, [f32; 2], LineClass, usize)> = BTreeMap::new();
    for (ei, e) in edges.iter().enumerate() {
        let lc_id = e.def.line_class as u8;
        for pt in [e.from_port_pos, e.to_port_pos] {
            let key = ((pt[0] * 2.0).round() as i32, (pt[1] * 2.0).round() as i32, lc_id);
            let entry = degree_map.entry(key).or_insert((0, pt, e.def.line_class, ei));
            entry.0 += 1;
        }
        for seg in &e.segments {
            for pt in [seg.0, seg.1] {
                if dist(pt, e.from_port_pos) > 1.0 && dist(pt, e.to_port_pos) > 1.0 {
                    // interior elbow
                    let key = ((pt[0] * 2.0).round() as i32, (pt[1] * 2.0).round() as i32, lc_id);
                    let entry = degree_map.entry(key).or_insert((0, pt, e.def.line_class, ei));
                    entry.0 += 1;
                }
            }
        }
    }
    for (cnt, pt, lc, ei) in degree_map.into_values() {
        if cnt >= 3 {
            push_j(pt, lc, ei);
        }
    }

    // Detect H×V non-connected crossings and place semicircular hop arcs on horizontal segments.
    let mut hop_list: Vec<(usize, CrossingHop)> = Vec::new();
    for i in 0..edges.len() {
        for j in (i + 1)..edges.len() {
            let share_port = dist(edges[i].from_port_pos, edges[j].from_port_pos) < 1.5
                || dist(edges[i].from_port_pos, edges[j].to_port_pos) < 1.5
                || dist(edges[i].to_port_pos, edges[j].from_port_pos) < 1.5
                || dist(edges[i].to_port_pos, edges[j].to_port_pos) < 1.5;
            if share_port {
                continue;
            }
            for (si, seg_a) in edges[i].segments.iter().enumerate() {
                for (sj, seg_b) in edges[j].segments.iter().enumerate() {
                    if let Some((pt, a_is_h)) = hv_strict_cross(*seg_a, *seg_b, 2.5) {
                        if seen_j.contains(&((pt[0] * 2.0).round() as i32, (pt[1] * 2.0).round() as i32)) {
                            continue;
                        }
                        if a_is_h {
                            hop_list.push((
                                i,
                                CrossingHop {
                                    seg_idx: si,
                                    center: pt,
                                    radius: 4.0,
                                },
                            ));
                        } else {
                            hop_list.push((
                                j,
                                CrossingHop {
                                    seg_idx: sj,
                                    center: pt,
                                    radius: 4.0,
                                },
                            ));
                        }
                    }
                }
            }
        }
    }
    for (ei, hop) in hop_list {
        edges[ei].hops.push(hop);
    }
    for e in &mut edges {
        e.hops.sort_by(|a, b| {
            a.seg_idx
                .cmp(&b.seg_idx)
                .then_with(|| a.center[0].total_cmp(&b.center[0]))
        });
    }

    let mut layers = sec.layers.clone();
    if layers.is_empty() {
        layers.push("ALL".to_owned());
    }

    CompiledDiagram {
        domain,
        title: if sec.title.is_empty() {
            domain.code().to_owned()
        } else {
            sec.title.clone()
        },
        canvas_size: sec.canvas_size,
        grid_step: sec.grid_step.max(4.0),
        swimlanes: sec.swimlanes.clone(),
        layers,
        nodes,
        edges,
        junctions,
    }
}

fn dist(a: [f32; 2], b: [f32; 2]) -> f32 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)).sqrt()
}

fn point_on_segment_interior(p: [f32; 2], seg: ([f32; 2], [f32; 2]), tol: f32) -> bool {
    if is_horiz(seg) {
        let min_x = seg.0[0].min(seg.1[0]);
        let max_x = seg.0[0].max(seg.1[0]);
        (p[1] - seg.0[1]).abs() <= tol && p[0] > min_x + 1.5 && p[0] < max_x - 1.5
    } else if is_vert(seg) {
        let min_y = seg.0[1].min(seg.1[1]);
        let max_y = seg.0[1].max(seg.1[1]);
        (p[0] - seg.0[0]).abs() <= tol && p[1] > min_y + 1.5 && p[1] < max_y - 1.5
    } else {
        false
    }
}

fn hv_strict_cross(
    a: ([f32; 2], [f32; 2]),
    b: ([f32; 2], [f32; 2]),
    margin: f32,
) -> Option<([f32; 2], bool)> {
    let (h, v, a_is_h) = if is_horiz(a) && is_vert(b) {
        (a, b, true)
    } else if is_vert(a) && is_horiz(b) {
        (b, a, false)
    } else {
        return None;
    };
    let hx0 = h.0[0].min(h.1[0]);
    let hx1 = h.0[0].max(h.1[0]);
    let hy = h.0[1];
    let vx = v.0[0];
    let vy0 = v.0[1].min(v.1[1]);
    let vy1 = v.0[1].max(v.1[1]);
    if vx > hx0 + margin && vx < hx1 - margin && hy > vy0 + margin && hy < vy1 - margin {
        Some(([vx, hy], a_is_h))
    } else {
        None
    }
}

// ---------------------------------------------------------------------------
// Inheritance merge & loader
// ---------------------------------------------------------------------------

fn merge_section(base: Option<SchematicSection>, overlay: Option<SchematicSection>) -> Option<SchematicSection> {
    match (base, overlay) {
        (None, None) => None,
        (Some(b), None) => Some(b),
        (None, Some(o)) => Some(o),
        (Some(mut b), Some(o)) => {
            if !o.title.is_empty() {
                b.title = o.title;
            }
            if o.canvas_size[0] > 0.0 && o.canvas_size[1] > 0.0 {
                b.canvas_size = o.canvas_size;
            }
            if !o.swimlanes.is_empty() {
                b.swimlanes = o.swimlanes;
            }
            if !o.layers.is_empty() {
                b.layers = o.layers;
            }
            for node in o.nodes {
                if let Some(existing) = b.nodes.iter_mut().find(|n| n.id == node.id) {
                    *existing = node;
                } else {
                    b.nodes.push(node);
                }
            }
            for edge in o.edges {
                if let Some(existing) = b.edges.iter_mut().find(|e| e.id == edge.id) {
                    *existing = edge;
                } else {
                    b.edges.push(edge);
                }
            }
            Some(b)
        }
    }
}

fn read_schematic_file(path: &Path) -> Result<SchematicFile, String> {
    let raw = std::fs::read_to_string(path)
        .map_err(|e| format!("reading {}: {e}", path.display()))?;
    toml::from_str::<SchematicFile>(&raw)
        .map_err(|e| format!("parsing {}: {e}", path.display()))
}

/// Load `crafts/<craft>/schematics.toml` (resolving `meta.inherit`), or auto-generate clean
/// orthogonal diagrams from `systems.toml` / `hardpoints.toml` / `HardwareGraphState` if absent.
pub fn load_or_generate_for_craft(pkg: &CraftPackage) -> Result<CraftSchematics, String> {
    let local_path = pkg.dir.join("schematics.toml");
    let parent_by_manifest = pkg
        .manifest
        .inherits_dir
        .as_deref()
        .filter(|s| !s.trim().is_empty())
        .map(|rel| pkg.dir.join(rel).join("schematics.toml"));

    if local_path.is_file() {
        let child = read_schematic_file(&local_path)?;
        if let Some(ref parent_id) = child.meta.inherit {
            let parent_path = pkg
                .dir
                .parent()
                .map(|d| d.join(parent_id).join("schematics.toml"))
                .ok_or_else(|| format!("cannot resolve parent craft '{parent_id}'"))?;
            let parent = read_schematic_file(&parent_path)?;
            let merged = SchematicFile {
                schema_version: child.schema_version.max(parent.schema_version),
                meta: SchematicMeta {
                    craft_id: pkg.manifest.id.clone(),
                    rev: child.meta.rev.clone(),
                    title: if child.meta.title.is_empty() {
                        parent.meta.title.clone()
                    } else {
                        child.meta.title.clone()
                    },
                    inherit: Some(parent_id.clone()),
                },
                prop: merge_section(parent.prop, child.prop),
                elec: merge_section(parent.elec, child.elec),
                bus: merge_section(parent.bus, child.bus),
                comm: merge_section(parent.comm, child.comm),
            };
            return Ok(build_from_file(
                pkg,
                merged,
                SchematicSource::InheritedFile {
                    child: local_path,
                    parent: parent_path,
                },
            ));
        }
        return Ok(build_from_file(
            pkg,
            child,
            SchematicSource::CustomFile(local_path),
        ));
    }

    if let Some(p_path) = parent_by_manifest {
        if p_path.is_file() {
            let parent = read_schematic_file(&p_path)?;
            return Ok(build_from_file(
                pkg,
                parent,
                SchematicSource::InheritedFile {
                    child: local_path,
                    parent: p_path,
                },
            ));
        }
    }

    Ok(auto_generate_schematics(pkg))
}

fn build_from_file(
    pkg: &CraftPackage,
    file: SchematicFile,
    source: SchematicSource,
) -> CraftSchematics {
    let auto = if file.prop.is_none()
        || file.elec.is_none()
        || file.bus.is_none()
        || file.comm.is_none()
    {
        Some(auto_generate_schematics(pkg))
    } else {
        None
    };

    let prop = file
        .prop
        .as_ref()
        .map(|s| compile_section(SchematicDomain::Prop, s))
        .unwrap_or_else(|| auto.as_ref().unwrap().prop.clone());
    let elec = file
        .elec
        .as_ref()
        .map(|s| compile_section(SchematicDomain::Elec, s))
        .unwrap_or_else(|| auto.as_ref().unwrap().elec.clone());
    let bus = file
        .bus
        .as_ref()
        .map(|s| compile_section(SchematicDomain::Bus, s))
        .unwrap_or_else(|| auto.as_ref().unwrap().bus.clone());
    let comm = file
        .comm
        .as_ref()
        .map(|s| compile_section(SchematicDomain::Comm, s))
        .unwrap_or_else(|| auto.as_ref().unwrap().comm.clone());

    CraftSchematics {
        craft_id: pkg.manifest.id.clone(),
        rev: if file.meta.rev.is_empty() {
            "A".to_owned()
        } else {
            file.meta.rev
        },
        source,
        prop,
        elec,
        bus,
        comm,
    }
}

// ---------------------------------------------------------------------------
// Parametric Auto-Generator (fallback when craft has no schematics.toml)
// ---------------------------------------------------------------------------

fn make_node(
    id: impl Into<String>,
    label: impl Into<String>,
    symbol: SymbolKind,
    x: f32,
    y: f32,
    w: f32,
    h: f32,
    bind: impl Into<String>,
    layer: &str,
) -> SchematicNodeDef {
    SchematicNodeDef {
        id: id.into(),
        label: label.into(),
        symbol,
        grid_pos: [x, y],
        size: [w, h],
        orient: 0,
        bind: bind.into(),
        layer: layer.to_owned(),
        hardpoint_id: None,
        control: None,
        hazard_guarded: false,
        params: BTreeMap::new(),
    }
}

fn make_edge(
    id: impl Into<String>,
    from: impl Into<String>,
    to: impl Into<String>,
    line_class: LineClass,
    arrow: bool,
    layer: &str,
) -> SchematicEdgeDef {
    SchematicEdgeDef {
        id: id.into(),
        from: from.into(),
        to: to.into(),
        line_class,
        waypoints: Vec::new(),
        bind_flow: None,
        bind_status: None,
        arrow,
        layer: layer.to_owned(),
        tag: None,
    }
}

fn tank_line_class(resource: crate::systems::campaign_contract::ResourceId) -> LineClass {
    use crate::systems::campaign_contract::ResourceId;
    match resource {
        ResourceId::Lox => LineClass::Lox,
        ResourceId::Lch4 | ResourceId::Lh2 | ResourceId::Hydrazine | ResourceId::Mmh | ResourceId::Htp => {
            LineClass::Lch4
        }
        ResourceId::Helium | ResourceId::GHe | ResourceId::GN2 => LineClass::GHe,
        _ => LineClass::Lch4,
    }
}

/// Automatically synthesize clean, orthogonal, non-overlapping `PROP`, `ELEC`, `BUS`, and `COMM`
/// diagrams directly from a craft's `systems.toml`, `hardpoints.toml`, and `HardwareGraphState`.
pub fn auto_generate_schematics(pkg: &CraftPackage) -> CraftSchematics {
    let hw = HardwareGraphState::compile(&pkg.hardware);

    // 1. PROP auto-gen
    let mut prop_sec = SchematicSection {
        title: format!("{} PROP P&ID (AUTO)", pkg.manifest.display_name.to_ascii_uppercase()),
        canvas_size: [760.0, 390.0],
        grid_step: 10.0,
        layers: vec!["ALL".into(), "FEED".into(), "PRESS".into(), "RCS".into(), "VENT".into()],
        ..Default::default()
    };
    let press_tanks: Vec<_> = pkg.systems.tanks.iter().filter(|t| t.role == "pressurant").collect();
    let rcs_tanks: Vec<_> = pkg.systems.tanks.iter().filter(|t| t.role == "rcs").collect();
    let main_tanks: Vec<_> = pkg
        .systems
        .tanks
        .iter()
        .filter(|t| t.role != "pressurant" && t.role != "rcs")
        .collect();

    let mut primary_target_ids: Vec<(String, LineClass)> = Vec::new();
    let n_main = main_tanks.len().max(1);
    let main_span = (n_main as f32 - 1.0) * 140.0;
    let main_x0 = 330.0 - main_span * 0.5;
    for (i, t) in main_tanks.iter().enumerate() {
        let tx = (main_x0 + i as f32 * 140.0).clamp(160.0, 500.0);
        let lc = tank_line_class(t.resource);
        let bind = if t.role == "main_ox" {
            "prop.lox_tank".to_owned()
        } else if t.role == "main_fuel" {
            "prop.lch4_tank".to_owned()
        } else {
            format!("prop.tank.{}", t.id)
        };
        let mut nd = make_node(
            t.id.clone(),
            t.id.to_ascii_uppercase(),
            SymbolKind::CryoTank,
            tx,
            90.0,
            88.0,
            84.0,
            bind,
            "FEED",
        );
        nd.hardpoint_id = Some(t.hardpoint_id.clone());
        prop_sec.nodes.push(nd);
        primary_target_ids.push((t.id.clone(), lc));

        // PRV vent port above tank
        let vid = format!("prv_{}", t.id);
        prop_sec.nodes.push(make_node(
            &vid,
            "PRV",
            SymbolKind::ReliefValvePrv,
            tx + 30.0,
            34.0,
            28.0,
            24.0,
            format!("prop.tank_prv.{}", t.id),
            "VENT",
        ));
        prop_sec.edges.push(make_edge(
            format!("e_prv_{i}"),
            format!("{}:north@0.84", t.id),
            format!("{vid}:south"),
            LineClass::Vent,
            true,
            "VENT",
        ));

        // Main feed valve below tank
        let vlvid = format!("vlv_{}", t.id);
        prop_sec.nodes.push(make_node(
            &vlvid,
            if i == 0 { "ISO" } else { "FEED" },
            SymbolKind::ValveLatch,
            tx + 28.0,
            204.0,
            32.0,
            24.0,
            if i == 0 && !hw.valves.valve_ids.is_empty() {
                format!("prop.valve.{}", hw.valves.valve_ids[0])
            } else {
                format!("prop.tank_iso.{}", t.id)
            },
            "FEED",
        ));
        prop_sec.edges.push(make_edge(
            format!("e_t_v_{i}"),
            format!("{}:south", t.id),
            format!("{vlvid}:north"),
            lc,
            true,
            "FEED",
        ));
    }

    // Engine centered under main tanks
    let eng_x = 330.0_f32;
    let mut eng_nd = make_node(
        pkg.systems.engine.id.clone(),
        pkg.systems.engine.id.to_ascii_uppercase(),
        SymbolKind::RocketEngine,
        eng_x - 38.0,
        290.0,
        76.0,
        78.0,
        "prop.engine",
        "FEED",
    );
    eng_nd.hardpoint_id = Some(pkg.systems.engine.hardpoint_id.clone());
    prop_sec.nodes.push(eng_nd);
    for (i, (tid, lc)) in primary_target_ids.iter().enumerate() {
        let vlvid = format!("vlv_{tid}");
        let frac = if primary_target_ids.len() == 1 {
            0.5
        } else {
            (0.2 + 0.6 * i as f32 / (primary_target_ids.len() - 1) as f32).clamp(0.15, 0.85)
        };
        let mut e = make_edge(
            format!("e_v_eng_{i}"),
            format!("{vlvid}:south"),
            format!("{}:north@{frac:.2}", pkg.systems.engine.id),
            *lc,
            true,
            "FEED",
        );
        e.waypoints = vec![
            [main_x0 + i as f32 * 140.0 + 44.0, 260.0],
            [eng_x - 38.0 + 76.0 * frac, 260.0],
        ];
        prop_sec.edges.push(e);
    }

    // Pressurant COPV on left
    if let Some(pt) = press_tanks.first() {
        let mut nd = make_node(
            pt.id.clone(),
            "HE COPV",
            SymbolKind::Copv,
            24.0,
            78.0,
            56.0,
            82.0,
            "prop.copv_he",
            "PRESS",
        );
        nd.hardpoint_id = Some(pt.hardpoint_id.clone());
        prop_sec.nodes.push(nd);
        let mut reg = make_node(
            "auto_he_reg",
            "REG",
            SymbolKind::PressureRegulator,
            104.0,
            106.0,
            34.0,
            26.0,
            "prop.reg_main",
            "PRESS",
        );
        reg.control = Some("prop.he_reg_toggle".into());
        prop_sec.nodes.push(reg);
        prop_sec.edges.push(make_edge(
            "e_copv_reg",
            format!("{}:east", pt.id),
            "auto_he_reg:west",
            LineClass::GHe,
            true,
            "PRESS",
        ));
        if let Some((first_tid, _)) = primary_target_ids.first() {
            prop_sec.edges.push(make_edge(
                "e_reg_t0",
                "auto_he_reg:east",
                format!("{first_tid}:west@0.35"),
                LineClass::GHe,
                true,
                "PRESS",
            ));
        }
    }

    // RCS tank + quad pods on right
    if let Some(rt) = rcs_tanks.first() {
        let mut nd = make_node(
            rt.id.clone(),
            "RCS TANK",
            SymbolKind::Copv,
            604.0,
            72.0,
            72.0,
            76.0,
            "prop.rcs_he",
            "RCS",
        );
        nd.hardpoint_id = Some(rt.hardpoint_id.clone());
        prop_sec.nodes.push(nd);
        let mut rreg = make_node(
            "auto_rcs_reg",
            "RCS REG",
            SymbolKind::PressureRegulator,
            622.0,
            174.0,
            36.0,
            26.0,
            "prop.rcs_reg",
            "RCS",
        );
        rreg.params.insert("sub".into(), format!("{:.0}b", pkg.systems.rcs_propulsion.regulator_bar));
        prop_sec.nodes.push(rreg);
        prop_sec.edges.push(make_edge(
            "e_rcst_reg",
            format!("{}:south", rt.id),
            "auto_rcs_reg:north",
            LineClass::GHe,
            true,
            "RCS",
        ));
        let mut qset: BTreeSet<u8> = BTreeSet::new();
        for th in &pkg.systems.rcs_thrusters {
            qset.insert(th.quad_index);
        }
        let quads: Vec<u8> = qset.into_iter().take(4).collect();
        let qn = quads.len().max(1);
        for (qi, q) in quads.iter().enumerate() {
            let qx = 576.0 + (qi % 2) as f32 * 82.0;
            let qy = 236.0 + (qi / 2) as f32 * 70.0;
            let qid = format!("auto_rcs_q{q}");
            let mut qnd = make_node(
                &qid,
                format!("Q{q}"),
                SymbolKind::RcsQuad,
                qx,
                qy,
                62.0,
                40.0,
                format!("prop.rcs_quad.{q}"),
                "RCS",
            );
            qnd.control = Some(format!("prop.rcs_quad_toggle.{q}"));
            prop_sec.nodes.push(qnd);
            let frac = if qn == 1 {
                0.5
            } else {
                (0.2 + 0.6 * qi as f32 / (qn - 1) as f32).clamp(0.15, 0.85)
            };
            let mut e = make_edge(
                format!("e_rreg_q{q}"),
                format!("auto_rcs_reg:south@{frac:.2}"),
                format!("{qid}:north"),
                LineClass::GHe,
                true,
                "RCS",
            );
            let bus_y = 216.0;
            e.waypoints = vec![
                [622.0 + 36.0 * frac, bus_y],
                [qx + 31.0, bus_y],
            ];
            prop_sec.edges.push(e);
        }
    }

    // 2. ELEC auto-gen
    let mut elec_sec = SchematicSection {
        title: format!("{} EPS SLD (AUTO)", pkg.manifest.display_name.to_ascii_uppercase()),
        canvas_size: [760.0, 410.0],
        grid_step: 10.0,
        layers: vec!["ALL".into(), "GEN".into(), "BATT".into(), "RAILS".into(), "PDU".into()],
        ..Default::default()
    };
    let bus_y = 148.0_f32;
    elec_sec.nodes.push(make_node(
        "auto_bus_28v",
        "28V MAIN BUS",
        SymbolKind::Busbar,
        40.0,
        bus_y,
        680.0,
        14.0,
        "elec.bus_28v",
        "ALL",
    ));
    let mut gen_items: Vec<(String, String, SymbolKind)> = Vec::new();
    for (i, sp) in pkg.systems.solar_panels.iter().enumerate() {
        let pv_bind = hw
            .power
            .pv_ids
            .get(i)
            .map(|id| format!("elec.pv.{id}"))
            .unwrap_or_else(|| format!("elec.panel.{i}"));
        gen_items.push((sp.id.clone(), sp.id.to_ascii_uppercase(), SymbolKind::PvArray));
        let _ = pv_bind;
    }
    let mut gen_binds: Vec<String> = pkg
        .systems
        .solar_panels
        .iter()
        .enumerate()
        .map(|(i, _)| {
            hw.power
                .pv_ids
                .get(i)
                .map(|id| format!("elec.pv.{id}"))
                .unwrap_or_else(|| format!("elec.panel.{i}"))
        })
        .collect();
    for ps in &pkg.systems.power_sources {
        let (id, lbl) = match ps {
            PowerSourceDef::FuelCell { id, .. } => (id.clone(), "FC"),
            PowerSourceDef::Rtg { id, .. } => (id.clone(), "RTG"),
        };
        gen_items.push((id.clone(), lbl.to_owned(), SymbolKind::MpptConverter));
        gen_binds.push("elec.bus_28v".to_owned());
    }
    let n_gen = gen_items.len().max(1);
    let mppt_x = 340.0_f32;
    elec_sec.nodes.push(make_node(
        "auto_mppt",
        "MPPT/CHG",
        SymbolKind::MpptConverter,
        mppt_x,
        88.0,
        96.0,
        32.0,
        "elec.mppt",
        "GEN",
    ));
    elec_sec.edges.push(make_edge(
        "e_mppt_bus",
        "auto_mppt:south",
        "auto_bus_28v:north@0.51",
        LineClass::Pwr28v,
        true,
        "GEN",
    ));
    for (gi, (id, lbl, sym)) in gen_items.iter().enumerate() {
        let cx = 140.0 + if n_gen == 1 {
            248.0
        } else {
            gi as f32 * (480.0 / (n_gen - 1) as f32)
        };
        let gx = cx - 48.0;
        elec_sec.nodes.push(make_node(
            id.clone(),
            lbl.clone(),
            *sym,
            gx,
            24.0,
            96.0,
            36.0,
            gen_binds[gi].clone(),
            "GEN",
        ));
        let tap_f = (0.2 + 0.6 * gi as f32 / n_gen.max(2) as f32).clamp(0.15, 0.85);
        elec_sec.edges.push(make_edge(
            format!("e_gen_{gi}"),
            format!("{id}:south"),
            format!("auto_mppt:north@{tap_f:.2}"),
            LineClass::Pwr28v,
            true,
            "GEN",
        ));
    }

    // Battery + contactor + GND on left
    elec_sec.nodes.push(make_node(
        "auto_cnt",
        "CNTCTR",
        SymbolKind::Contactor,
        78.0,
        186.0,
        44.0,
        24.0,
        "elec.contactor",
        "BATT",
    ));
    let mut bms = make_node(
        "auto_bms",
        "BMS PACK",
        SymbolKind::BatteryStack,
        44.0,
        236.0,
        112.0,
        66.0,
        "elec.bms",
        "BATT",
    );
    bms.control = Some("elec.bms_ovrd_toggle".into());
    bms.hazard_guarded = true;
    elec_sec.nodes.push(bms);
    elec_sec.nodes.push(make_node(
        "auto_gnd_batt",
        "GND",
        SymbolKind::GroundReturn,
        84.0,
        336.0,
        32.0,
        24.0,
        "elec.gnd",
        "BATT",
    ));
    elec_sec.edges.push(make_edge(
        "e_bus_cnt",
        "auto_bus_28v:south@0.09",
        "auto_cnt:north",
        LineClass::Pwr28v,
        false,
        "BATT",
    ));
    elec_sec.edges.push(make_edge(
        "e_cnt_bms",
        "auto_cnt:south",
        "auto_bms:north",
        LineClass::Pwr28v,
        false,
        "BATT",
    ));
    elec_sec.edges.push(make_edge(
        "e_bms_gnd",
        "auto_bms:south",
        "auto_gnd_batt:north",
        LineClass::Pwr28v,
        false,
        "BATT",
    ));

    // DC-DC rails (preserving parent_rail cascade)
    let mut top_rails: Vec<usize> = Vec::new();
    let mut child_rails: Vec<(usize, usize)> = Vec::new();
    for ri in 0..hw.power.rail_ids.len() {
        let pid = hw.power.rail_parent_idx[ri];
        if pid >= 0 && (pid as usize) < hw.power.rail_ids.len() {
            child_rails.push((ri, pid as usize));
        } else {
            top_rails.push(ri);
        }
    }
    let mut rail_x_map: BTreeMap<usize, f32> = BTreeMap::new();
    for (k, &ri) in top_rails.iter().enumerate() {
        let rid = &hw.power.rail_ids[ri];
        let rx = 196.0 + k as f32 * 98.0;
        rail_x_map.insert(ri, rx);
        let lc = rail_line_class(hw.power.rail_v_out_nom[ri]);
        elec_sec.nodes.push(make_node(
            rid.clone(),
            short_tag(rid, 10),
            SymbolKind::DcDcConverter,
            rx,
            196.0,
            82.0,
            40.0,
            format!("elec.rail.{rid}"),
            "RAILS",
        ));
        let tap_x = rx + 41.0;
        let frac = ((tap_x - 40.0) / 680.0).clamp(0.05, 0.95);
        elec_sec.edges.push(make_edge(
            format!("e_bus_r_{k}"),
            format!("auto_bus_28v:south@{frac:.2}"),
            format!("{rid}:north"),
            lc,
            true,
            "RAILS",
        ));
    }
    for (ci, (ri, pid)) in child_rails.iter().enumerate() {
        let rid = &hw.power.rail_ids[*ri];
        let par_id = &hw.power.rail_ids[*pid];
        let rx = rail_x_map.get(pid).copied().unwrap_or(280.0) + (ci as f32) * 0.0;
        let lc = rail_line_class(hw.power.rail_v_out_nom[*ri]);
        elec_sec.nodes.push(make_node(
            rid.clone(),
            short_tag(rid, 10),
            SymbolKind::DcDcConverter,
            rx,
            274.0,
            82.0,
            40.0,
            format!("elec.rail.{rid}"),
            "RAILS",
        ));
        elec_sec.edges.push(make_edge(
            format!("e_rc_{ci}"),
            format!("{par_id}:south"),
            format!("{rid}:north"),
            lc,
            true,
            "RAILS",
        ));
    }

    // SSPCs
    for (si, sid) in hw.power.sspc_ids.iter().take(4).enumerate() {
        let sx = 196.0 + si as f32 * 98.0;
        let sy = 342.0_f32;
        elec_sec.nodes.push(make_node(
            sid.clone(),
            short_tag(sid, 10),
            SymbolKind::SspcFuse,
            sx,
            sy,
            78.0,
            30.0,
            format!("elec.sspc.{sid}"),
            "PDU",
        ));
        let (src_id, src_is_child, src_ri) = if let Some(&first_top) = top_rails.first() {
            if let Some(&(child_ri, _)) = child_rails.iter().find(|(_, p)| *p == first_top) {
                if si == 0 {
                    (hw.power.rail_ids[child_ri].clone(), true, child_ri)
                } else {
                    (hw.power.rail_ids[first_top].clone(), false, first_top)
                }
            } else {
                (hw.power.rail_ids[first_top].clone(), false, first_top)
            }
        } else {
            ("auto_bus_28v".to_owned(), false, usize::MAX)
        };
        if src_id == "auto_bus_28v" {
            let frac = ((sx + 39.0 - 40.0) / 680.0).clamp(0.05, 0.95);
            elec_sec.edges.push(make_edge(
                format!("e_sspc_{si}"),
                format!("auto_bus_28v:south@{frac:.2}"),
                format!("{sid}:north"),
                LineClass::Pwr28v,
                true,
                "PDU",
            ));
        } else {
            let src_x = rail_x_map.get(&src_ri).copied().unwrap_or(196.0);
            let src_cx = src_x + 41.0;
            let mid_y = if src_is_child { 328.0 } else { 256.0 };
            let mut e = make_edge(
                format!("e_sspc_{si}"),
                format!("{src_id}:south"),
                format!("{sid}:north"),
                LineClass::Pwr12v,
                true,
                "PDU",
            );
            if (src_cx - (sx + 39.0)).abs() > 0.5 {
                e.waypoints = vec![[src_cx, mid_y], [sx + 39.0, mid_y]];
            }
            elec_sec.edges.push(e);
        }
    }

    // Compact PDU breaker row on right
    let pdu_codes = ["AVN", "COM", "HTR", "TRN"];
    for (bi, code) in pdu_codes.iter().enumerate() {
        let bx = 594.0 + (bi % 2) as f32 * 64.0;
        let by = 196.0 + (bi / 2) as f32 * 56.0;
        let bid = format!("auto_cb_{}", code.to_ascii_lowercase());
        let mut nd = make_node(
            &bid,
            *code,
            SymbolKind::BreakerSwitch,
            bx,
            by,
            48.0,
            26.0,
            format!("elec.breaker.{}", code.to_ascii_lowercase()),
            "PDU",
        );
        nd.control = Some(format!("elec.breaker_toggle.{}", code.to_ascii_lowercase()));
        elec_sec.nodes.push(nd);
        let frac = ((bx + 24.0 - 40.0) / 680.0).clamp(0.05, 0.95);
        elec_sec.edges.push(make_edge(
            format!("e_cb_{bi}"),
            format!("auto_bus_28v:south@{frac:.2}"),
            format!("{bid}:north"),
            LineClass::Pwr28v,
            false,
            "PDU",
        ));
    }

    // 3. BUS auto-gen
    let mut bus_sec = SchematicSection {
        title: format!("{} AVIONICS & BUS (AUTO)", pkg.manifest.display_name.to_ascii_uppercase()),
        canvas_size: [780.0, 380.0],
        grid_step: 10.0,
        layers: vec!["ALL".into(), "PWR".into(), "DATA".into(), "ACT/VLV".into(), "PYRO/XDCR".into()],
        ..Default::default()
    };
    let fcc_n = pkg.systems.avionics.fcc_strings.max(1).min(2);
    for fi in 0..fcc_n {
        let fx = 190.0 + fi as f32 * 180.0;
        let lbl = if fi == 0 { "FCC-A" } else { "FCC-B" };
        bus_sec.nodes.push(make_node(
            format!("auto_fcc_{fi}"),
            lbl,
            SymbolKind::FccHost,
            fx,
            18.0,
            120.0,
            34.0,
            if fi == 0 { "bus.fcc.a" } else { "bus.fcc.b" },
            "DATA",
        ));
    }
    for (bi, bid) in hw.buses.ids.iter().take(6).enumerate() {
        let by = 82.0 + bi as f32 * 30.0;
        let lc = bus_line_class(hw.buses.protocol[bi]);
        bus_sec.nodes.push(make_node(
            bid.clone(),
            short_tag(bid, 12),
            SymbolKind::BusTrunk,
            40.0,
            by,
            700.0,
            12.0,
            format!("bus.bus.{bid}"),
            "DATA",
        ));
        let fi = if fcc_n > 1 && bi % 2 == 1 { 1 } else { 0 };
        let tap_x = if fi == 0 { 250.0_f32 } else { 430.0_f32 };
        let f_bus = ((tap_x - 40.0) / 700.0).clamp(0.05, 0.95);
        bus_sec.edges.push(make_edge(
            format!("e_fcc_b_{bi}"),
            format!("auto_fcc_{fi}:south"),
            format!("{bid}:north@{f_bus:.4}"),
            lc,
            false,
            "DATA",
        ));
        if fcc_n > 1 && hw.buses.ids.len() == 1 {
            let f_bus1 = ((430.0_f32 - 40.0) / 700.0).clamp(0.05, 0.95);
            bus_sec.edges.push(make_edge(
                "e_fcc1_b_0",
                "auto_fcc_1:south",
                format!("{bid}:north@{f_bus1:.4}"),
                lc,
                false,
                "DATA",
            ));
        }
    }
    // Actuators & valves on bottom row (no burst discs!)
    let mut bot_items: Vec<(String, String, SymbolKind, String, &str)> = Vec::new();
    for aid in hw.actuators.ids.iter().take(3) {
        bot_items.push((aid.clone(), short_tag(aid, 10), SymbolKind::ActuatorMotor, format!("bus.act.{aid}"), "ACT/VLV"));
    }
    for vid in hw.valves.valve_ids.iter().take(2) {
        bot_items.push((vid.clone(), short_tag(vid, 10), SymbolKind::ValveSolenoid, format!("prop.valve.{vid}"), "ACT/VLV"));
    }
    for tid in hw.transducers.ids.iter().take(3) {
        bot_items.push((tid.clone(), short_tag(tid, 10), SymbolKind::Transducer, format!("bus.xdcr.{tid}"), "PYRO/XDCR"));
    }
    if bot_items.is_empty() {
        for pid in hw.rf_pyro.init_ids.iter().take(2) {
            bot_items.push((pid.clone(), short_tag(pid, 10), SymbolKind::PyroSquib, format!("bus.pyro_init.{pid}"), "PYRO/XDCR"));
        }
    }
    let nb = bot_items.len().max(1);
    let step_x = (700.0 / nb as f32).clamp(86.0, 140.0);
    let first_bus = hw.buses.ids.first().cloned().unwrap_or_else(|| "auto_fcc_0".into());
    for (k, (id, lbl, sym, bind, lyr)) in bot_items.iter().enumerate() {
        let bx = 40.0 + k as f32 * step_x;
        let bw = (step_x - 10.0).min(86.0);
        bus_sec.nodes.push(make_node(
            id.clone(),
            lbl.clone(),
            *sym,
            bx,
            290.0,
            bw,
            40.0,
            bind.clone(),
            lyr,
        ));
        let cx = bx + bw * 0.5;
        let f_bus = ((cx - 40.0) / 700.0).clamp(0.05, 0.95);
        bus_sec.edges.push(make_edge(
            format!("e_bdev_{k}"),
            format!("{first_bus}:south@{f_bus:.2}"),
            format!("{id}:north"),
            LineClass::DataCan,
            true,
            lyr,
        ));
    }

    // 4. COMM auto-gen
    let mut comm_sec = SchematicSection {
        title: format!("{} COMM RF CHAIN (AUTO)", pkg.manifest.display_name.to_ascii_uppercase()),
        canvas_size: [740.0, 220.0],
        grid_step: 10.0,
        layers: vec!["ALL".into(), "TX".into(), "RX".into(), "RF".into()],
        ..Default::default()
    };
    comm_sec.nodes.push(make_node("auto_txrx", "RF TX/RX", SymbolKind::RfTransceiver, 18.0, 82.0, 74.0, 48.0, "comm.txrx", "ALL"));
    comm_sec.nodes.push(make_node(
        "auto_sspa",
        hw.rf_pyro.amp_ids.first().map(|s| short_tag(s, 10)).unwrap_or_else(|| "SSPA".into()),
        SymbolKind::RfAmpSspa,
        134.0,
        42.0,
        82.0,
        36.0,
        hw.rf_pyro.amp_ids.first().map(|s| format!("comm.amp.{s}")).unwrap_or_else(|| "comm.txrx".into()),
        "TX",
    ));
    comm_sec.nodes.push(make_node(
        "auto_lna",
        hw.rf_pyro.lna_ids.first().map(|s| short_tag(s, 10)).unwrap_or_else(|| "LNA".into()),
        SymbolKind::RfAmpSspa,
        134.0,
        130.0,
        82.0,
        36.0,
        hw.rf_pyro.lna_ids.first().map(|s| format!("comm.lna.{s}")).unwrap_or_else(|| "comm.txrx".into()),
        "RX",
    ));
    comm_sec.nodes.push(make_node("auto_sw", "SW/DIPX", SymbolKind::RfSwitch, 266.0, 88.0, 42.0, 36.0, "comm.rf_sw", "RF"));
    comm_sec.nodes.push(make_node("auto_wg", "WAVEGUIDE", SymbolKind::Waveguide, 354.0, 46.0, 62.0, 28.0, "comm.waveguide", "RF"));
    let mut hga = make_node("auto_hga", "HGA", SymbolKind::AntennaDish, 464.0, 36.0, 48.0, 48.0, "comm.hga", "RF");
    hga.hardpoint_id = Some(pkg.systems.comms.hga_hardpoint_id.clone());
    comm_sec.nodes.push(hga);
    let mut lga = make_node("auto_lga", "LGA", SymbolKind::AntennaOmni, 464.0, 128.0, 48.0, 40.0, "comm.lga", "RF");
    lga.hardpoint_id = Some(pkg.systems.comms.lga_hardpoint_id.clone());
    comm_sec.nodes.push(lga);
    comm_sec.nodes.push(make_node("auto_dsn", "DSN STA", SymbolKind::GroundStation, 620.0, 74.0, 96.0, 64.0, "comm.dsn", "RF"));

    comm_sec.edges.push(make_edge("e_tx_amp", "auto_txrx:east@0.3", "auto_sspa:west", LineClass::RfCoax, true, "TX"));
    comm_sec.edges.push(make_edge("e_rx_lna", "auto_lna:west", "auto_txrx:east@0.7", LineClass::RfCoax, true, "RX"));
    comm_sec.edges.push(make_edge("e_amp_sw", "auto_sspa:east", "auto_sw:north", LineClass::RfCoax, true, "TX"));
    comm_sec.edges.push(make_edge("e_lna_sw", "auto_sw:south", "auto_lna:east", LineClass::RfCoax, true, "RX"));
    comm_sec.edges.push(make_edge("e_sw_wg", "auto_sw:east@0.3", "auto_wg:west", LineClass::RfCoax, true, "RF"));
    comm_sec.edges.push(make_edge("e_wg_hga", "auto_wg:east", "auto_hga:west", LineClass::RfCoax, true, "RF"));
    comm_sec.edges.push(make_edge("e_sw_lga", "auto_sw:east@0.7", "auto_lga:west", LineClass::RfCoax, true, "RF"));
    let mut beam_h = make_edge("e_hga_dsn", "auto_hga:east", "auto_dsn:west@0.35", LineClass::RfBeam, true, "RF");
    beam_h.bind_status = Some("comm.link".into());
    comm_sec.edges.push(beam_h);
    let mut beam_l = make_edge("e_lga_dsn", "auto_lga:east", "auto_dsn:west@0.65", LineClass::RfBeam, true, "RF");
    beam_l.bind_status = Some("comm.link".into());
    comm_sec.edges.push(beam_l);

    CraftSchematics {
        craft_id: pkg.manifest.id.clone(),
        rev: "AUTO".to_owned(),
        source: SchematicSource::AutoGenerated,
        prop: compile_section(SchematicDomain::Prop, &prop_sec),
        elec: compile_section(SchematicDomain::Elec, &elec_sec),
        bus: compile_section(SchematicDomain::Bus, &bus_sec),
        comm: compile_section(SchematicDomain::Comm, &comm_sec),
    }
}

fn rail_line_class(v_nom: f64) -> LineClass {
    let av = v_nom.abs();
    if av >= 20.0 {
        LineClass::Pwr28v
    } else if (av - 15.0).abs() < 1.0 {
        LineClass::Pwr15v
    } else if av >= 9.0 {
        LineClass::Pwr12v
    } else if av >= 4.2 {
        LineClass::Pwr5v
    } else {
        LineClass::Pwr3v3
    }
}

fn bus_line_class(p: crate::systems::hardware::BusProtocol) -> LineClass {
    use crate::systems::hardware::BusProtocol;
    match p {
        BusProtocol::Can | BusProtocol::CanFd | BusProtocol::MilStd1553B => LineClass::DataCan,
        BusProtocol::SpaceWire => LineClass::DataSpw,
        BusProtocol::EthernetTsn => LineClass::DataTsn,
        BusProtocol::I2c => LineClass::DataI2c,
        BusProtocol::Spi => LineClass::DataSpi,
        BusProtocol::Rs422 => LineClass::DataRs422,
    }
}

fn short_tag(s: &str, max_chars: usize) -> String {
    let upper = s.to_ascii_uppercase();
    if upper.chars().count() <= max_chars {
        upper
    } else {
        upper.chars().take(max_chars).collect()
    }
}

// ---------------------------------------------------------------------------
// Comprehensive Validator
// ---------------------------------------------------------------------------

pub fn is_valid_bind_key(pkg: &CraftPackage, hw: &HardwareGraphState, key: &str) -> bool {
    let k = key.trim();
    if k.is_empty() {
        return false;
    }
    match k {
        "prop.lox_tank"
        | "prop.lch4_tank"
        | "prop.copv_he"
        | "prop.rcs_he"
        | "prop.reg_main"
        | "prop.rcs_reg"
        | "prop.engine"
        | "prop.chilldown"
        | "prop.rcs_xfeed"
        | "prop.he_purge"
        | "elec.bus_28v"
        | "elec.mppt"
        | "elec.contactor"
        | "elec.bms"
        | "elec.gnd"
        | "bus.fcc.a"
        | "bus.fcc.b"
        | "comm.txrx"
        | "comm.rf_sw"
        | "comm.waveguide"
        | "comm.hga"
        | "comm.lga"
        | "comm.dsn"
        | "comm.link" => return true,
        _ => {}
    }
    if let Some(rest) = k.strip_prefix("prop.tank.") {
        return pkg.systems.tanks.iter().any(|t| t.id == rest);
    }
    if let Some(rest) = k.strip_prefix("prop.tank_prv.") {
        return pkg.systems.tanks.iter().any(|t| t.id == rest);
    }
    if let Some(rest) = k.strip_prefix("prop.tank_iso.") {
        return pkg.systems.tanks.iter().any(|t| t.id == rest);
    }
    if let Some(rest) = k.strip_prefix("prop.valve.") {
        return hw.valves.valve_ids.iter().any(|x| x == rest);
    }
    if let Some(rest) = k.strip_prefix("prop.check.") {
        return hw.valves.cv_ids.iter().any(|x| x == rest)
            || pkg.systems.plumbing.iter().any(|p| p.id == rest);
    }
    if let Some(rest) = k.strip_prefix("prop.burst.") {
        return hw.valves.bd_ids.iter().any(|x| x == rest);
    }
    if let Some(rest) = k.strip_prefix("prop.prv.") {
        return hw.valves.prv_ids.iter().any(|x| x == rest)
            || pkg.systems.plumbing.iter().any(|p| p.id == rest);
    }
    if let Some(rest) = k.strip_prefix("prop.filter.") {
        return hw.valves.flt_ids.iter().any(|x| x == rest)
            || pkg.systems.plumbing.iter().any(|p| p.id == rest);
    }
    if let Some(rest) = k.strip_prefix("prop.hx.") {
        return hw.valves.hx_ids.iter().any(|x| x == rest)
            || pkg.systems.plumbing.iter().any(|p| p.id == rest);
    }
    if let Some(rest) = k.strip_prefix("prop.vent.") {
        return pkg.hardpoints.components.iter().any(|c| c.id == rest)
            || pkg.systems.plumbing.iter().any(|p| p.to_node == rest);
    }
    if let Some(rest) = k.strip_prefix("prop.rcs_quad.") {
        return rest.parse::<usize>().map(|i| i < 4).unwrap_or(false);
    }
    if let Some(rest) = k.strip_prefix("elec.pv.") {
        return hw.power.pv_ids.iter().any(|x| x == rest);
    }
    if let Some(rest) = k.strip_prefix("elec.panel.") {
        return rest
            .parse::<usize>()
            .map(|i| i < pkg.systems.solar_panels.len())
            .unwrap_or(false);
    }
    if let Some(rest) = k.strip_prefix("elec.rail.") {
        return hw.power.rail_ids.iter().any(|x| x == rest);
    }
    if let Some(rest) = k.strip_prefix("elec.sspc.") {
        return hw.power.sspc_ids.iter().any(|x| x == rest);
    }
    if let Some(rest) = k.strip_prefix("elec.breaker.") {
        return matches!(rest, "avn" | "com" | "htr" | "trn" | "cryo" | "cry" | "pld" | "pay" | "tie");
    }
    if let Some(rest) = k.strip_prefix("bus.bus.") {
        return hw.buses.ids.iter().any(|x| x == rest);
    }
    if let Some(rest) = k.strip_prefix("bus.sup.") {
        return hw.power.sup_ids.iter().any(|x| x == rest);
    }
    if let Some(rest) = k.strip_prefix("bus.clk.") {
        return hw.power.clk_ids.iter().any(|x| x == rest);
    }
    if let Some(rest) = k.strip_prefix("bus.adc.") {
        return hw.power.adc_ids.iter().any(|x| x == rest);
    }
    if let Some(rest) = k.strip_prefix("bus.act.") {
        return hw.actuators.ids.iter().any(|x| x == rest);
    }
    if let Some(rest) = k.strip_prefix("bus.pyro_bank.") {
        return hw.rf_pyro.bank_ids.iter().any(|x| x == rest);
    }
    if let Some(rest) = k.strip_prefix("bus.pyro_init.") {
        return hw.rf_pyro.init_ids.iter().any(|x| x == rest);
    }
    if let Some(rest) = k.strip_prefix("bus.xdcr.") {
        return hw.transducers.ids.iter().any(|x| x == rest);
    }
    if let Some(rest) = k.strip_prefix("comm.amp.") {
        return hw.rf_pyro.amp_ids.iter().any(|x| x == rest);
    }
    if let Some(rest) = k.strip_prefix("comm.lna.") {
        return hw.rf_pyro.lna_ids.iter().any(|x| x == rest);
    }
    false
}

pub fn validate_schematics(pkg: &CraftPackage, sch: &CraftSchematics) -> SchematicValidationReport {
    let hw = HardwareGraphState::compile(&pkg.hardware);
    let mut rpt = SchematicValidationReport {
        craft_id: pkg.manifest.id.clone(),
        source: sch.source.short_label().to_owned(),
        ..Default::default()
    };

    for domain in SchematicDomain::ALL {
        let d = sch.diagram(domain);
        let mut st = DomainValidationStats {
            domain: domain.code().to_owned(),
            nodes: d.nodes.len(),
            edges: d.edges.len(),
            hops: d.total_hops(),
            junctions: d.junctions.len(),
            ..Default::default()
        };

        // 1. Bind validity
        for n in &d.nodes {
            if !is_valid_bind_key(pkg, &hw, &n.def.bind) {
                st.dead_binds += 1;
                rpt.errors.push(format!(
                    "[{}] node '{}' has dead bind '{}'",
                    domain.code(),
                    n.def.id,
                    n.def.bind
                ));
            }
            if let Some(ref hp) = n.def.hardpoint_id {
                if pkg.hardpoints.find(hp).is_none() {
                    rpt.warnings.push(format!(
                        "[{}] node '{}' references unknown hardpoint '{}'",
                        domain.code(),
                        n.def.id,
                        hp
                    ));
                }
            }
            // Bounds & text-inside-box clip check
            let [x0, y0, x1, y1] = n.rect;
            if x0 < -1.0 || y0 < -1.0 || x1 > d.canvas_size[0] + 1.0 || y1 > d.canvas_size[1] + 1.0 {
                st.text_clips += 1;
                rpt.errors.push(format!(
                    "[{}] node '{}' box [{x0:.0},{y0:.0},{x1:.0},{y1:.0}] exceeds canvas {}x{}",
                    domain.code(),
                    n.def.id,
                    d.canvas_size[0],
                    d.canvas_size[1]
                ));
            }
            if n.def.symbol.is_boxed_label() {
                let avail_w = (x1 - x0) - 4.0;
                let est_w = n.def.label.chars().count() as f32 * 5.0;
                if est_w > avail_w + 4.0 {
                    st.text_clips += 1;
                    rpt.errors.push(format!(
                        "[{}] node '{}' label '{}' ({est_w:.0}px) clips box width {avail_w:.0}px",
                        domain.code(),
                        n.def.id,
                        n.def.label
                    ));
                }
            }
            // Reachability / orphan check
            if n.upstream_edges.is_empty() && n.downstream_edges.is_empty() {
                st.orphans += 1;
                rpt.errors.push(format!(
                    "[{}] node '{}' is unreachable (degree 0)",
                    domain.code(),
                    n.def.id
                ));
            }
        }

        // 2. Pairwise AABB overlap check (strict >= 0.5 px clearance)
        for i in 0..d.nodes.len() {
            for j in (i + 1)..d.nodes.len() {
                let a = d.nodes[i].rect;
                let b = d.nodes[j].rect;
                let ov_x = a[2].min(b[2]) - a[0].max(b[0]);
                let ov_y = a[3].min(b[3]) - a[1].max(b[1]);
                if ov_x > -0.1 && ov_y > -0.1 {
                    st.overlaps += 1;
                    rpt.errors.push(format!(
                        "[{}] node overlap: '{}' and '{}' ({ov_x:.1}x{ov_y:.1}px)",
                        domain.code(),
                        d.nodes[i].def.id,
                        d.nodes[j].def.id
                    ));
                }
            }
        }

        // 3. Edge ports, binds & orthogonality check
        for e in &d.edges {
            if e.from_node_idx.is_none() {
                st.dangling_ports += 1;
                rpt.errors.push(format!(
                    "[{}] edge '{}' dangling from port '{}'",
                    domain.code(),
                    e.def.id,
                    e.def.from
                ));
            }
            if e.to_node_idx.is_none() {
                st.dangling_ports += 1;
                rpt.errors.push(format!(
                    "[{}] edge '{}' dangling to port '{}'",
                    domain.code(),
                    e.def.id,
                    e.def.to
                ));
            }
            if let Some(ref bf) = e.def.bind_flow {
                if !is_valid_bind_key(pkg, &hw, bf) {
                    st.dead_binds += 1;
                    rpt.errors.push(format!(
                        "[{}] edge '{}' dead bind_flow '{bf}'",
                        domain.code(),
                        e.def.id
                    ));
                }
            }
            if let Some(ref bs) = e.def.bind_status {
                if !is_valid_bind_key(pkg, &hw, bs) {
                    st.dead_binds += 1;
                    rpt.errors.push(format!(
                        "[{}] edge '{}' dead bind_status '{bs}'",
                        domain.code(),
                        e.def.id
                    ));
                }
            }
            for seg in &e.segments {
                let dx = (seg.1[0] - seg.0[0]).abs();
                let dy = (seg.1[1] - seg.0[1]).abs();
                if dx > 0.25 && dy > 0.25 {
                    st.diagonal_edges += 1;
                    rpt.errors.push(format!(
                        "[{}] edge '{}' has diagonal segment ({:.1},{:.1})->({:.1},{:.1})",
                        domain.code(),
                        e.def.id,
                        seg.0[0],
                        seg.0[1],
                        seg.1[0],
                        seg.1[1]
                    ));
                }
            }
        }

        // 4. Verify zero un-hopped 4-way '+' crossings
        let j_set: BTreeSet<(i32, i32)> = d
            .junctions
            .iter()
            .map(|j| ((j.pos[0] * 2.0).round() as i32, (j.pos[1] * 2.0).round() as i32))
            .collect();
        for i in 0..d.edges.len() {
            for j in (i + 1)..d.edges.len() {
                let share = dist(d.edges[i].from_port_pos, d.edges[j].from_port_pos) < 1.5
                    || dist(d.edges[i].from_port_pos, d.edges[j].to_port_pos) < 1.5
                    || dist(d.edges[i].to_port_pos, d.edges[j].from_port_pos) < 1.5
                    || dist(d.edges[i].to_port_pos, d.edges[j].to_port_pos) < 1.5;
                if share {
                    continue;
                }
                for sa in &d.edges[i].segments {
                    for sb in &d.edges[j].segments {
                        if let Some((pt, _)) = hv_strict_cross(*sa, *sb, 2.5) {
                            let key = ((pt[0] * 2.0).round() as i32, (pt[1] * 2.0).round() as i32);
                            if j_set.contains(&key) {
                                continue;
                            }
                            let has_hop = d.edges[i]
                                .hops
                                .iter()
                                .chain(d.edges[j].hops.iter())
                                .any(|h| dist(h.center, pt) < 1.5);
                            if !has_hop {
                                st.unhopped_crossings += 1;
                                rpt.errors.push(format!(
                                    "[{}] unhopped crossing between '{}' and '{}' at ({:.1},{:.1})",
                                    domain.code(),
                                    d.edges[i].def.id,
                                    d.edges[j].def.id,
                                    pt[0],
                                    pt[1]
                                ));
                            }
                        }
                    }
                }
            }
        }

        rpt.domains.push(st);
    }

    rpt
}

// ---------------------------------------------------------------------------
// SVG + JSON Bounding-Box Audit Exporter
// ---------------------------------------------------------------------------

fn svg_escape(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
}

pub fn dump_schematics_svg(
    pkg: &CraftPackage,
    sch: &CraftSchematics,
    out_dir: &Path,
) -> Result<PathBuf, String> {
    std::fs::create_dir_all(out_dir)
        .map_err(|e| format!("mkdir {}: {e}", out_dir.display()))?;

    for domain in SchematicDomain::ALL {
        let d = sch.diagram(domain);
        let mut svg = String::with_capacity(8192);
        let _ = writeln!(
            svg,
            r##"<svg xmlns="http://www.w3.org/2000/svg" width="{}" height="{}" viewBox="0 0 {} {}">"##,
            d.canvas_size[0] as u32,
            d.canvas_size[1] as u32,
            d.canvas_size[0] as u32,
            d.canvas_size[1] as u32
        );
        let _ = writeln!(
            svg,
            r##"<rect width="100%" height="100%" fill="#0A0E14"/>"##
        );
        for sw in &d.swimlanes {
            let [x, y, w, h] = sw.rect;
            let _ = writeln!(
                svg,
                r##"<rect x="{x:.1}" y="{y:.1}" width="{w:.1}" height="{h:.1}" fill="#10161F" fill-opacity="0.35" stroke="#2A3546" stroke-dasharray="4,3"/>"##
            );
            let _ = writeln!(
                svg,
                r##"<text x="{:.1}" y="{:.1}" fill="#8594A6" font-family="monospace" font-size="8">{}</text>"##,
                x + 5.0,
                y + 10.0,
                svg_escape(&sw.label)
            );
        }
        // Edges with hop arcs
        for e in &d.edges {
            let col = e.def.line_class.stroke_hex();
            let dash = e
                .def
                .line_class
                .dash_svg()
                .map(|d| format!(r#" stroke-dasharray="{d}""#))
                .unwrap_or_default();
            for (si, seg) in e.segments.iter().enumerate() {
                let mut hops: Vec<f32> = e
                    .hops
                    .iter()
                    .filter(|h| h.seg_idx == si)
                    .map(|h| h.center[0])
                    .collect();
                if hops.is_empty() || !is_horiz(*seg) {
                    let _ = writeln!(
                        svg,
                        r##"<line x1="{:.1}" y1="{:.1}" x2="{:.1}" y2="{:.1}" stroke="{col}" stroke-width="1.3"{dash}/>"##,
                        seg.0[0], seg.0[1], seg.1[0], seg.1[1]
                    );
                } else {
                    let left_to_right = seg.1[0] >= seg.0[0];
                    hops.sort_by(|a, b| a.total_cmp(b));
                    if !left_to_right {
                        hops.reverse();
                    }
                    let y = seg.0[1];
                    let mut d_str = format!("M {:.1} {:.1}", seg.0[0], y);
                    for hx in hops {
                        let (x_start, x_end, sweep) = if left_to_right {
                            (hx - 4.0, hx + 4.0, 1)
                        } else {
                            (hx + 4.0, hx - 4.0, 0)
                        };
                        let _ = write!(
                            d_str,
                            " L {x_start:.1} {y:.1} A 4 4 0 0 {sweep} {x_end:.1} {y:.1}"
                        );
                    }
                    let _ = write!(d_str, " L {:.1} {:.1}", seg.1[0], y);
                    let _ = writeln!(
                        svg,
                        r##"<path d="{d_str}" fill="none" stroke="{col}" stroke-width="1.3"{dash}/>"##
                    );
                }
            }
        }
        // Junction dots
        for j in &d.junctions {
            let col = j.line_class.stroke_hex();
            let _ = writeln!(
                svg,
                r##"<circle cx="{:.1}" cy="{:.1}" r="2.4" fill="{col}"/>"##,
                j.pos[0], j.pos[1]
            );
        }
        // Nodes
        for n in &d.nodes {
            let [x0, y0, x1, y1] = n.rect;
            let w = x1 - x0;
            let h = y1 - y0;
            let _ = writeln!(
                svg,
                r##"<rect x="{x0:.1}" y="{y0:.1}" width="{w:.1}" height="{h:.1}" fill="#10161F" stroke="#46566E" rx="2"/>"##
            );
            let _ = writeln!(
                svg,
                r##"<text x="{:.1}" y="{:.1}" fill="#E6ECF2" font-family="monospace" font-size="8" text-anchor="middle" dominant-baseline="middle">{}</text>"##,
                0.5 * (x0 + x1),
                0.5 * (y0 + y1),
                svg_escape(&n.def.label)
            );
        }
        let _ = writeln!(svg, "</svg>");
        let path = out_dir.join(format!("{}_{}.svg", sch.craft_id, domain.slug()));
        std::fs::write(&path, svg).map_err(|e| format!("writing {}: {e}", path.display()))?;
    }

    let report = validate_schematics(pkg, sch);
    let json_path = out_dir.join(format!("{}_schematics_audit.json", sch.craft_id));
    let json = serde_json::to_string_pretty(&report)
        .map_err(|e| format!("serializing audit json: {e}"))?;
    std::fs::write(&json_path, json).map_err(|e| format!("writing {}: {e}", json_path.display()))?;
    Ok(json_path)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn load_craft(id: &str) -> CraftPackage {
        let dir = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../crafts")
            .join(id);
        CraftPackage::load_from_dir(&dir).expect("load craft package")
    }

    #[test]
    fn port_parser_supports_fractional_and_indexed_taps() {
        let (n, s, f) = parse_port("bus_28v:south@0.25").expect("valid port");
        assert_eq!(n, "bus_28v");
        assert_eq!(s, PortSide::South);
        assert!((f - 0.25).abs() < 1e-4);
        assert!(parse_port("bad_port").is_none());
    }

    #[test]
    fn autogen_fallback_validates_for_test_probe_and_apollo_lm_block2() {
        for cid in ["_test_probe", "apollo_lm_block2"] {
            let pkg = load_craft(cid);
            assert!(
                !pkg.dir.join("schematics.toml").is_file(),
                "{cid} must not have schematics.toml so auto-gen fallback is exercised"
            );
            let sch = load_or_generate_for_craft(&pkg).expect("auto-gen");
            assert_eq!(sch.source, SchematicSource::AutoGenerated);
            let rpt = validate_schematics(&pkg, &sch);
            assert!(rpt.is_ok(), "{cid} auto-gen validation errors: {:?}", rpt.errors);
        }
    }

    #[test]
    fn svg_export_writes_valid_svgs_and_bbox_audit_json() {
        let pkg = load_craft("_test_probe");
        let sch = auto_generate_schematics(&pkg);
        let out = std::env::temp_dir().join("cislunar_schematics_svg_test");
        let json_p = dump_schematics_svg(&pkg, &sch, &out).expect("dump svg");
        assert!(json_p.is_file());
        for d in SchematicDomain::ALL {
            let p = out.join(format!("_test_probe_{}.svg", d.slug()));
            assert!(p.is_file(), "missing {}", p.display());
            let txt = std::fs::read_to_string(&p).expect("read svg");
            assert!(txt.contains("<svg") && txt.contains("</svg>"));
        }
        let _ = std::fs::remove_dir_all(&out);
    }

    #[test]
    fn custom_and_inherited_schematics_validate_cleanly() {
        let nc_pkg = load_craft("nova_c");
        let nc_sch = load_or_generate_for_craft(&nc_pkg).expect("load nova_c schematics");
        assert!(matches!(nc_sch.source, SchematicSource::CustomFile(_)));
        let nc_rpt = validate_schematics(&nc_pkg, &nc_sch);
        assert!(
            nc_rpt.is_ok(),
            "nova_c validation errors: {:?}",
            nc_rpt.errors
        );

        let y_pkg = load_craft("nova_c_yocto");
        let y_sch = load_or_generate_for_craft(&y_pkg).expect("load nova_c_yocto schematics");
        assert!(matches!(y_sch.source, SchematicSource::InheritedFile { .. }));
        let y_rpt = validate_schematics(&y_pkg, &y_sch);
        assert!(
            y_rpt.is_ok(),
            "nova_c_yocto validation errors: {:?}",
            y_rpt.errors
        );
    }
}
