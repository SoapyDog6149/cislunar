//! Directed fluid plumbing graph: check valves, latch valves, regulators, filters,
//! heat exchangers, crossfeed, helium purge, PRV vents, pressure drop (ΔP), and leak isolation.

use serde::{Deserialize, Serialize};

use crate::craft::{PlumbingEdgeDef, PlumbingEdgeKind};
use crate::systems::campaign_contract::ResourceId;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PlumbingSegmentState {
    pub id: String,
    pub from_node: String,
    pub to_node: String,
    pub kind: PlumbingEdgeKind,
    pub resource: ResourceId,
    pub open: bool,
    pub stuck_open: bool,
    pub stuck_closed: bool,
    pub flow_resistance_bar_per_kg_s: f64,
    pub nominal_pressure_drop_bar: f64,
    pub regulated_bar: Option<f64>,
    pub leak_rate_kg_s: f64,
    pub flow_rate_kg_s: f64,
    pub delta_p_bar: f64,
    pub upstream_bar: f64,
    pub downstream_bar: f64,
    pub backflow_blocked: bool,
    pub cumulative_leaked_kg: f64,
    /// Net Positive Suction Head available (m of liquid column).
    #[serde(default = "default_npsh_avail")]
    pub npsh_available_m: f64,
    /// Net Positive Suction Head required to prevent orifice cavitation (m).
    #[serde(default = "default_npsh_req")]
    pub npsh_required_m: f64,
    /// Cavitation discharge-coefficient multiplier [0.25..1.0].
    #[serde(default = "default_cd_one")]
    pub cavitation_cd_factor: f64,
}

fn default_npsh_avail() -> f64 { 15.0 }
fn default_npsh_req() -> f64 { 2.5 }
fn default_cd_one() -> f64 { 1.0 }

impl PlumbingSegmentState {
    pub fn from_def(d: &PlumbingEdgeDef) -> Self {
        Self {
            id: d.id.clone(),
            from_node: d.from_node.clone(),
            to_node: d.to_node.clone(),
            kind: d.kind,
            resource: d.resource,
            open: d.initially_open,
            stuck_open: false,
            stuck_closed: false,
            flow_resistance_bar_per_kg_s: d.flow_resistance_bar_per_kg_s.max(0.0),
            nominal_pressure_drop_bar: d.nominal_pressure_drop_bar.max(0.0),
            regulated_bar: d.regulated_bar,
            leak_rate_kg_s: 0.0,
            flow_rate_kg_s: 0.0,
            delta_p_bar: 0.0,
            upstream_bar: 0.0,
            downstream_bar: 0.0,
            backflow_blocked: false,
            cumulative_leaked_kg: 0.0,
            npsh_available_m: default_npsh_avail(),
            npsh_required_m: default_npsh_req(),
            cavitation_cd_factor: 1.0,
        }
    }

    /// Update NPSH margin and orifice cavitation Cd factor from upstream tank pressure & vapor pressure.
    pub fn update_cavitation(&mut self, p_upstream_bar: f64, p_sat_bar: f64, rho_kg_m3: f64) -> f64 {
        let dp_pa = (p_upstream_bar - p_sat_bar).max(0.0) * 1e5;
        let denom = (rho_kg_m3.max(50.0) * 9.80665).max(1.0);
        self.npsh_available_m = dp_pa / denom;
        if self.npsh_available_m >= self.npsh_required_m {
            self.cavitation_cd_factor = 1.0;
        } else {
            let ratio = (self.npsh_available_m / self.npsh_required_m.max(0.1)).clamp(0.0, 1.0);
            self.cavitation_cd_factor = 0.25 + 0.75 * ratio.sqrt();
        }
        self.cavitation_cd_factor
    }

    pub fn is_passing(&self) -> bool {
        self.stuck_open || (self.open && !self.stuck_closed)
    }

    pub fn set_commanded_open(&mut self, open: bool) -> bool {
        if self.stuck_open || self.stuck_closed {
            return false;
        }
        self.open = open;
        true
    }
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct PlumbingGraph {
    pub segments: Vec<PlumbingSegmentState>,
    pub total_leaked_kg: f64,
    pub crossfeed_open: bool,
    pub he_purge_active: bool,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct PlumbingFlowInput {
    pub lox_tank_bar: f64,
    pub lch4_tank_bar: f64,
    pub copv_bar: f64,
    pub rcs_tank_bar: f64,
    pub mdot_lox_kg_s: f64,
    pub mdot_lch4_kg_s: f64,
    pub mdot_rcs_kg_s: f64,
    pub lox_prv_open: bool,
    pub lch4_prv_open: bool,
    pub lox_vent_kg_s: f64,
    pub lch4_vent_kg_s: f64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct PlumbingFlowOutput {
    pub leaked_lox_kg: f64,
    pub leaked_lch4_kg: f64,
    pub leaked_he_kg: f64,
    pub leaked_rcs_kg: f64,
    pub main_feed_drop_bar: f64,
    pub lox_path_open: bool,
    pub lch4_path_open: bool,
}

impl PlumbingGraph {
    pub fn from_defs(defs: &[PlumbingEdgeDef]) -> Self {
        Self {
            segments: defs.iter().map(PlumbingSegmentState::from_def).collect(),
            total_leaked_kg: 0.0,
            crossfeed_open: defs
                .iter()
                .any(|d| d.kind == PlumbingEdgeKind::Crossfeed && d.initially_open),
            he_purge_active: defs
                .iter()
                .any(|d| d.kind == PlumbingEdgeKind::Purge && d.initially_open),
        }
    }

    pub fn nova_c_default() -> Self {
        Self {
            segments: vec![
                PlumbingSegmentState {
                    id: "he_reg_lox".into(),
                    from_node: "copv_he".into(),
                    to_node: "lox_main".into(),
                    kind: PlumbingEdgeKind::Regulator,
                    resource: ResourceId::Helium,
                    open: true,
                    stuck_open: false,
                    stuck_closed: false,
                    flow_resistance_bar_per_kg_s: 1.5,
                    nominal_pressure_drop_bar: 0.15,
                    regulated_bar: Some(3.2),
                    leak_rate_kg_s: 0.0,
                    flow_rate_kg_s: 0.0,
                    delta_p_bar: 0.0,
                    upstream_bar: 270.0,
                    downstream_bar: 3.2,
                    backflow_blocked: false,
                    cumulative_leaked_kg: 0.0,
                    npsh_available_m: default_npsh_avail(),
                    npsh_required_m: default_npsh_req(),
                    cavitation_cd_factor: 1.0,
                },
                PlumbingSegmentState {
                    id: "lox_feed_chk".into(),
                    from_node: "lox_main".into(),
                    to_node: "vr900_engine".into(),
                    kind: PlumbingEdgeKind::CheckValve,
                    resource: ResourceId::Lox,
                    open: true,
                    stuck_open: false,
                    stuck_closed: false,
                    flow_resistance_bar_per_kg_s: 0.25,
                    nominal_pressure_drop_bar: 0.10,
                    regulated_bar: None,
                    leak_rate_kg_s: 0.0,
                    flow_rate_kg_s: 0.0,
                    delta_p_bar: 0.0,
                    upstream_bar: 3.2,
                    downstream_bar: 3.1,
                    backflow_blocked: false,
                    cumulative_leaked_kg: 0.0,
                    npsh_available_m: default_npsh_avail(),
                    npsh_required_m: default_npsh_req(),
                    cavitation_cd_factor: 1.0,
                },
                PlumbingSegmentState {
                    id: "lch4_feed_chk".into(),
                    from_node: "lch4_main".into(),
                    to_node: "vr900_engine".into(),
                    kind: PlumbingEdgeKind::CheckValve,
                    resource: ResourceId::Lch4,
                    open: true,
                    stuck_open: false,
                    stuck_closed: false,
                    flow_resistance_bar_per_kg_s: 0.25,
                    nominal_pressure_drop_bar: 0.10,
                    regulated_bar: None,
                    leak_rate_kg_s: 0.0,
                    flow_rate_kg_s: 0.0,
                    delta_p_bar: 0.0,
                    upstream_bar: 3.2,
                    downstream_bar: 3.1,
                    backflow_blocked: false,
                    cumulative_leaked_kg: 0.0,
                    npsh_available_m: default_npsh_avail(),
                    npsh_required_m: default_npsh_req(),
                    cavitation_cd_factor: 1.0,
                },
            ],
            total_leaked_kg: 0.0,
            crossfeed_open: false,
            he_purge_active: false,
        }
    }

    pub fn find(&self, id: &str) -> Option<&PlumbingSegmentState> {
        self.segments.iter().find(|s| s.id == id)
    }

    pub fn find_mut(&mut self, id: &str) -> Option<&mut PlumbingSegmentState> {
        self.segments.iter_mut().find(|s| s.id == id)
    }

    pub fn set_open(&mut self, id: &str, open: bool) -> bool {
        if let Some(s) = self.find_mut(id) {
            let ok = s.set_commanded_open(open);
            self.crossfeed_open = self
                .segments
                .iter()
                .any(|e| e.kind == PlumbingEdgeKind::Crossfeed && e.is_passing());
            self.he_purge_active = self
                .segments
                .iter()
                .any(|e| e.kind == PlumbingEdgeKind::Purge && e.is_passing());
            ok
        } else {
            false
        }
    }

    pub fn set_crossfeed(&mut self, open: bool) {
        self.crossfeed_open = open;
        for seg in &mut self.segments {
            if seg.kind == PlumbingEdgeKind::Crossfeed {
                seg.set_commanded_open(open);
            }
        }
    }

    pub fn set_leak(&mut self, id: &str, rate_kg_s: f64) {
        if let Some(s) = self.find_mut(id) {
            s.leak_rate_kg_s = rate_kg_s.max(0.0);
        }
    }

    pub fn clear_leaks_and_faults(&mut self) {
        for s in &mut self.segments {
            s.leak_rate_kg_s = 0.0;
            s.stuck_open = false;
            s.stuck_closed = false;
            if s.kind != PlumbingEdgeKind::PrvVent
                && s.kind != PlumbingEdgeKind::Crossfeed
                && s.kind != PlumbingEdgeKind::Purge
            {
                s.open = true;
            }
        }
    }

    pub fn any_leak_active(&self) -> bool {
        self.segments
            .iter()
            .any(|s| s.is_passing() && s.leak_rate_kg_s > 1e-8)
    }

    pub fn step_flow(&mut self, dt_s: f64, inp: PlumbingFlowInput) -> PlumbingFlowOutput {
        let mut out = PlumbingFlowOutput {
            lox_path_open: true,
            lch4_path_open: true,
            ..Default::default()
        };
        let dt = dt_s.max(0.0);

        // Compute whether feed paths to main engine remain open (if modeled explicitly).
        let has_lox_feed = self.segments.iter().any(|s| {
            s.resource == ResourceId::Lox
                && matches!(
                    s.kind,
                    PlumbingEdgeKind::CheckValve
                        | PlumbingEdgeKind::LatchValve
                        | PlumbingEdgeKind::Filter
                        | PlumbingEdgeKind::HeatExchanger
                        | PlumbingEdgeKind::Pipe
                )
        });
        let has_lch4_feed = self.segments.iter().any(|s| {
            s.resource == ResourceId::Lch4
                && matches!(
                    s.kind,
                    PlumbingEdgeKind::CheckValve
                        | PlumbingEdgeKind::LatchValve
                        | PlumbingEdgeKind::Filter
                        | PlumbingEdgeKind::HeatExchanger
                        | PlumbingEdgeKind::Pipe
                )
        });
        if has_lox_feed {
            out.lox_path_open = self
                .segments
                .iter()
                .filter(|s| {
                    s.resource == ResourceId::Lox
                        && matches!(
                            s.kind,
                            PlumbingEdgeKind::CheckValve
                                | PlumbingEdgeKind::LatchValve
                                | PlumbingEdgeKind::Filter
                                | PlumbingEdgeKind::HeatExchanger
                                | PlumbingEdgeKind::Pipe
                        )
                })
                .all(|s| s.is_passing());
        }
        if has_lch4_feed {
            out.lch4_path_open = self
                .segments
                .iter()
                .filter(|s| {
                    s.resource == ResourceId::Lch4
                        && matches!(
                            s.kind,
                            PlumbingEdgeKind::CheckValve
                                | PlumbingEdgeKind::LatchValve
                                | PlumbingEdgeKind::Filter
                                | PlumbingEdgeKind::HeatExchanger
                                | PlumbingEdgeKind::Pipe
                        )
                })
                .all(|s| s.is_passing());
        }

        let mut max_main_dp = 0.0_f64;
        for s in &mut self.segments {
            if s.kind == PlumbingEdgeKind::PrvVent {
                let (open, up, vent_rate) = match s.resource {
                    ResourceId::Lox => (inp.lox_prv_open, inp.lox_tank_bar, inp.lox_vent_kg_s),
                    ResourceId::Lch4 => (inp.lch4_prv_open, inp.lch4_tank_bar, inp.lch4_vent_kg_s),
                    _ => (false, 0.0, 0.0),
                };
                s.open = open || s.stuck_open;
                s.upstream_bar = up;
                s.downstream_bar = 0.0;
                s.flow_rate_kg_s = if s.is_passing() { vent_rate } else { 0.0 };
                s.delta_p_bar = if s.is_passing() { up } else { 0.0 };
                s.backflow_blocked = false;
                continue;
            }

            let src_p = if s.resource.is_rcs_species() {
                inp.rcs_tank_bar
            } else {
                match s.resource {
                    ResourceId::Lox => inp.lox_tank_bar,
                    ResourceId::Lch4 => inp.lch4_tank_bar,
                    ResourceId::Helium => inp.copv_bar,
                    _ => 2.5,
                }
            };
            s.upstream_bar = src_p;

            if !s.is_passing() {
                s.flow_rate_kg_s = 0.0;
                s.delta_p_bar = 0.0;
                s.downstream_bar = 0.0;
                s.backflow_blocked = false;
                continue;
            }

            let nom_mdot = if s.resource.is_rcs_species() && s.kind != PlumbingEdgeKind::Purge {
                inp.mdot_rcs_kg_s
            } else {
                match (s.kind, s.resource) {
                    (PlumbingEdgeKind::Purge, ResourceId::Helium) => {
                        if src_p > 0.5 { 0.002 } else { 0.0 }
                    }
                    (_, ResourceId::Lox) => inp.mdot_lox_kg_s,
                    (_, ResourceId::Lch4) => inp.mdot_lch4_kg_s,
                    (PlumbingEdgeKind::Regulator, ResourceId::Helium) => {
                        let target = s.regulated_bar.unwrap_or(3.2);
                        if src_p > target && (inp.lox_tank_bar < target || inp.lch4_tank_bar < target) {
                            0.008
                        } else {
                            0.0
                        }
                    }
                    _ => 0.0,
                }
            };

            let dp = if nom_mdot > 1e-8 {
                s.nominal_pressure_drop_bar + s.flow_resistance_bar_per_kg_s * nom_mdot
            } else {
                0.0
            };
            let down_p = if let Some(reg) = s.regulated_bar {
                reg.min(src_p)
            } else {
                (src_p - dp).max(0.0)
            };
            // Check valves block backflow whenever downstream exceeds upstream.
            if s.kind == PlumbingEdgeKind::CheckValve && down_p > src_p + 1e-4 {
                s.backflow_blocked = true;
                s.flow_rate_kg_s = 0.0;
                s.delta_p_bar = 0.0;
                s.downstream_bar = down_p;
            } else {
                s.backflow_blocked = false;
                s.flow_rate_kg_s = nom_mdot + s.leak_rate_kg_s;
                s.delta_p_bar = dp;
                s.downstream_bar = down_p;
                if matches!(s.resource, ResourceId::Lox | ResourceId::Lch4) {
                    max_main_dp = max_main_dp.max(dp);
                }
            }

            if s.leak_rate_kg_s > 1e-9 && dt > 0.0 && src_p > 0.02 {
                let dm = s.leak_rate_kg_s * dt;
                s.cumulative_leaked_kg += dm;
                self.total_leaked_kg += dm;
                if s.resource.is_rcs_species() {
                    out.leaked_rcs_kg += dm;
                } else {
                    match s.resource {
                        ResourceId::Lox => out.leaked_lox_kg += dm,
                        ResourceId::Lch4 => out.leaked_lch4_kg += dm,
                        ResourceId::Helium => out.leaked_he_kg += dm,
                        _ => {}
                    }
                }
            }
        }
        out.main_feed_drop_bar = max_main_dp;
        self.crossfeed_open = self
            .segments
            .iter()
            .any(|e| e.kind == PlumbingEdgeKind::Crossfeed && e.is_passing());
        self.he_purge_active = self
            .segments
            .iter()
            .any(|e| e.kind == PlumbingEdgeKind::Purge && e.is_passing());
        out
    }
}
