//! Interactive parametric schematic viewport renderer (`PROP`, `ELEC`, `BUS`, `COMM`).
//!
//! Includes drawing title block, `[FIT]` / `[-]` / `[+]` / `[KEY]` / `[RLD]` controls,
//! layer filter chips, hover tooltip (`ID | VAL | RAIL | BUS | CMD/SW | BIND`), cross-probing
//! across all open synoptics, and 2-step 45° diagonal hazard-tape confirmation bars for guarded nodes.

use egui::{Align2, Color32, CornerRadius, FontId, Frame, Margin, Pos2, Rect, Sense, Stroke, StrokeKind, Ui, Vec2};
use sim::craft::CraftPackage;
use sim::schematics::{
    load_or_generate_for_craft, CompiledDiagram, CraftSchematics, SchematicDomain,
};
use sim::systems::hardware::HardwareTargetKind;
use sim::systems::VehicleSystemsState;

use crate::schematics::binding::{
    compile_bindings, evaluate_node, execute_control, propagate_energization_and_flow,
    CompiledBindings, LiveNodeData, ResolvedControl, MAX_DIAGRAM_NODES,
};
use crate::schematics::symbols::{
    draw_symbol_legend_sheet, paint_edge, paint_symbol, snap, snap_pos, state_style, SymbolDrawInput,
    SymbolState,
};
use crate::synoptics::{paint_hazard_tape_border, sharp_button};
use crate::theme::{
    ACT_CYAN, BG_HEADER, BG_PANEL, BG_VOID, BORDER_HAIRLINE, BORDER_STRONG, CAUT_AMBER,
    DIM_NEUTRAL, HAZARD_YELLOW, LABEL_WHITE, NOM_GREEN, RADIUS, TEXT_SECONDARY, WARN_RED,
};

#[derive(Clone, Debug)]
pub struct SchematicViewportState {
    pub zoom: f32,
    pub pan: Vec2,
    pub auto_fitted: bool,
    pub active_layer: String,
    pub last_layer: String,
    pub legend_open: bool,
    pub expanded: bool,
    pub last_view_size: Vec2,
    pub armed_node_idx: Option<usize>,
    pub armed_until_s: f64,
}

impl Default for SchematicViewportState {
    fn default() -> Self {
        Self {
            zoom: 1.0,
            pan: Vec2::ZERO,
            auto_fitted: false,
            active_layer: "ALL".to_owned(),
            last_layer: "ALL".to_owned(),
            legend_open: false,
            expanded: false,
            last_view_size: Vec2::ZERO,
            armed_node_idx: None,
            armed_until_s: 0.0,
        }
    }
}

/// Minimum legible zoom floor inside narrow sidebar viewports so 25–39 node diagrams never shrink to unreadable specks.
pub const MIN_LEGIBLE_SIDEBAR_ZOOM: f32 = 0.70;

impl SchematicViewportState {
    /// Compute visible diagram bounds (repacking vertically/horizontally when a non-ALL layer filter is active).
    pub fn visible_bounds(&self, diagram: &CompiledDiagram) -> ([f32; 2], [f32; 2]) {
        if self.active_layer == "ALL" {
            return ([0.0, 0.0], diagram.canvas_size);
        }
        let mut min_x = f32::INFINITY;
        let mut min_y = f32::INFINITY;
        let mut max_x = f32::NEG_INFINITY;
        let mut max_y = f32::NEG_INFINITY;
        let lyr_match = |l: &str| l == "ALL" || l == self.active_layer;
        for sw in &diagram.swimlanes {
            if lyr_match(&sw.layer) {
                min_x = min_x.min(sw.rect[0]);
                min_y = min_y.min(sw.rect[1]);
                max_x = max_x.max(sw.rect[0] + sw.rect[2]);
                max_y = max_y.max(sw.rect[1] + sw.rect[3]);
            }
        }
        for nd in &diagram.nodes {
            if lyr_match(&nd.def.layer) {
                min_x = min_x.min(nd.rect[0]);
                min_y = min_y.min(nd.rect[1] - 24.0); // room for compact cross-layer port stubs
                max_x = max_x.max(nd.rect[2]);
                max_y = max_y.max(nd.rect[3] + 18.0); // room for below-symbol labels
            }
        }
        if !min_x.is_finite() || max_x <= min_x || max_y <= min_y {
            return ([0.0, 0.0], diagram.canvas_size);
        }
        let pad = 14.0_f32;
        ([min_x - pad, min_y - pad], [max_x + pad, max_y + pad])
    }

    pub fn fit_to_canvas(&mut self, diagram: &CompiledDiagram, view_size: Vec2) {
        let (bmin, bmax) = self.visible_bounds(diagram);
        let cw = (bmax[0] - bmin[0]).max(80.0);
        let ch = (bmax[1] - bmin[1]).max(60.0);
        let zx = (view_size.x - 10.0).max(40.0) / cw;
        let zy = (view_size.y - 10.0).max(40.0) / ch;
        let raw_z = zx.min(zy);
        // Never shrink dense diagrams into postage-stamp specks in narrow sidebars;
        // enforce a legible zoom floor and let the operator pan or click [FULL].
        let min_z = if view_size.x < 460.0 && diagram.nodes.len() >= 16 {
            MIN_LEGIBLE_SIDEBAR_ZOOM
        } else {
            0.42
        };
        let z = raw_z.clamp(min_z, 2.2);
        self.zoom = z;
        let cx = 0.5 * (bmin[0] + bmax[0]);
        let cy = 0.5 * (bmin[1] + bmax[1]);
        self.pan = Vec2::new(view_size.x * 0.5 - cx * z, view_size.y * 0.5 - cy * z);
        self.auto_fitted = true;
        self.last_layer = self.active_layer.clone();
    }
}

#[derive(Clone, Debug, Default)]
pub struct CrossProbeState {
    pub selected_id: Option<String>,
    pub selected_domain: Option<SchematicDomain>,
    pub selected_hw: Option<(HardwareTargetKind, usize, String)>,
    pub selected_hardpoint_id: Option<String>,
    /// Downstream node IDs highlighted across open synoptics.
    pub downstream_ids: Vec<String>,
    /// One-shot focus request set by C&W alert click: `(domain, node_id)`.
    pub focus_request: Option<(SchematicDomain, String)>,
}

impl CrossProbeState {
    pub fn clear(&mut self) {
        self.selected_id = None;
        self.selected_domain = None;
        self.selected_hw = None;
        self.selected_hardpoint_id = None;
        self.downstream_ids.clear();
    }

    pub fn select_node(
        &mut self,
        diagram: &CompiledDiagram,
        node_idx: usize,
        hw_target: Option<(HardwareTargetKind, usize)>,
    ) {
        let Some(n) = diagram.nodes.get(node_idx) else { return };
        self.selected_id = Some(n.def.id.clone());
        self.selected_domain = Some(diagram.domain);
        self.selected_hw = hw_target.map(|(k, i)| (k, i, n.def.id.clone()));
        self.selected_hardpoint_id = n.def.hardpoint_id.clone();
        self.downstream_ids.clear();
        // BFS downstream along compiled edges
        let mut queue = vec![node_idx];
        let mut visited = [false; MAX_DIAGRAM_NODES];
        if node_idx < MAX_DIAGRAM_NODES {
            visited[node_idx] = true;
        }
        while let Some(u) = queue.pop() {
            for &ei in &diagram.nodes[u].downstream_edges {
                if let Some(v) = diagram.edges.get(ei).and_then(|e| e.to_node_idx) {
                    if v < MAX_DIAGRAM_NODES && !visited[v] {
                        visited[v] = true;
                        self.downstream_ids.push(diagram.nodes[v].def.id.clone());
                        queue.push(v);
                    }
                }
            }
        }
    }

    pub fn is_highlighted(&self, node_id: &str) -> bool {
        self.selected_id.as_deref() == Some(node_id)
            || self.downstream_ids.iter().any(|s| s == node_id)
    }
}

#[derive(Clone, Debug, Default)]
pub struct SchematicsCache {
    pub craft_id: String,
    pub schematics: Option<CraftSchematics>,
    pub prop_bindings: Option<CompiledBindings>,
    pub elec_bindings: Option<CompiledBindings>,
    pub bus_bindings: Option<CompiledBindings>,
    pub comm_bindings: Option<CompiledBindings>,
    pub last_error: Option<String>,
}

impl SchematicsCache {
    pub fn ensure_loaded(&mut self, pkg: &CraftPackage, sys: &VehicleSystemsState) {
        if self.craft_id == pkg.manifest.id && self.schematics.is_some() {
            return;
        }
        self.reload(pkg, sys);
    }

    pub fn reload(&mut self, pkg: &CraftPackage, sys: &VehicleSystemsState) {
        self.craft_id = pkg.manifest.id.clone();
        match load_or_generate_for_craft(pkg) {
            Ok(sch) => {
                self.prop_bindings = Some(compile_bindings(&sch.prop, sys));
                self.elec_bindings = Some(compile_bindings(&sch.elec, sys));
                self.bus_bindings = Some(compile_bindings(&sch.bus, sys));
                self.comm_bindings = Some(compile_bindings(&sch.comm, sys));
                self.schematics = Some(sch);
                self.last_error = None;
            }
            Err(e) => {
                self.last_error = Some(e);
            }
        }
    }

    pub fn bindings(&self, domain: SchematicDomain) -> Option<&CompiledBindings> {
        match domain {
            SchematicDomain::Prop => self.prop_bindings.as_ref(),
            SchematicDomain::Elec => self.elec_bindings.as_ref(),
            SchematicDomain::Bus => self.bus_bindings.as_ref(),
            SchematicDomain::Comm => self.comm_bindings.as_ref(),
        }
    }
}

pub struct SchematicCanvasResult {
    pub reload_requested: bool,
    pub pending_control: Option<ResolvedControl>,
}

/// Draw crisp flight-deck toolbar + interactive orthogonal vector schematic canvas.
/// Zero dev/file provenance strings (`schematics.toml`, `CUSTOM:`, `INHERIT:`, `AUTO-GEN`, `REV`, `| LIVE`)
/// are rendered in the operational header; provenance & reload live inside the `[KEY]` popover/tooltip.
#[allow(clippy::too_many_arguments)]
pub fn draw_schematic_canvas(
    ui: &mut Ui,
    domain: SchematicDomain,
    schematics: &CraftSchematics,
    bindings: &CompiledBindings,
    sys: &VehicleSystemsState,
    vp: &mut SchematicViewportState,
    cross_probe: &mut CrossProbeState,
    height: f32,
    throttle: f32,
    now_s: f64,
    is_replay: bool,
    show_layer_chips: bool,
) -> SchematicCanvasResult {
    let diagram = schematics.diagram(domain);
    let mut reload_requested = false;
    let mut pending_control: Option<ResolvedControl> = None;

    let ppp = ui.ctx().pixels_per_point().max(1.0);
    let w = ui.available_width().max(220.0);
    let fsw_badge = sys.flight_computer.architecture_badge();

    // 1. Minimal flight-deck toolbar strip: [FIT] [-] [+] [KEY] ([FULL] when narrow/expandable) + domain layer chips
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 3.0;
        if sharp_button(ui, "FIT", false, ACT_CYAN, 28.0, 15.0).clicked() {
            vp.fit_to_canvas(diagram, Vec2::new(w, height));
        }
        if sharp_button(ui, "-", false, TEXT_SECONDARY, 17.0, 15.0).clicked() {
            vp.zoom = (vp.zoom - 0.14).clamp(0.40, 2.5);
        }
        if sharp_button(ui, "+", false, TEXT_SECONDARY, 17.0, 15.0).clicked() {
            vp.zoom = (vp.zoom + 0.14).clamp(0.40, 2.5);
        }
        let key_resp = sharp_button(ui, "KEY", vp.legend_open, ACT_CYAN, 28.0, 15.0);
        if key_resp.clicked() {
            vp.legend_open = !vp.legend_open;
        }
        if key_resp.hovered() {
            let tip = format!(
                "{} | FSW {} | {} ({})",
                schematics.craft_id.to_ascii_uppercase(),
                fsw_badge,
                schematics.source.short_label(),
                schematics.rev
            );
            egui::show_tooltip_text(ui.ctx(), ui.layer_id(), ui.id().with(("sch_key_tip", domain.slug())), tip);
        }
        if domain != SchematicDomain::Bus {
            let full_lbl = if vp.expanded { "STD" } else { "FULL" };
            if sharp_button(ui, full_lbl, vp.expanded, ACT_CYAN, 34.0, 15.0).clicked() {
                vp.expanded = !vp.expanded;
                vp.auto_fitted = false;
            }
        }
        if show_layer_chips && !diagram.layers.is_empty() {
            ui.add_space(4.0);
            for lyr in &diagram.layers {
                let lw = (lyr.len() as f32 * 5.6 + 10.0).max(26.0);
                let active = vp.active_layer == *lyr;
                if sharp_button(ui, lyr, active, ACT_CYAN, lw, 15.0).clicked() {
                    if vp.active_layer != *lyr {
                        vp.active_layer = lyr.clone();
                        vp.auto_fitted = false;
                    }
                }
            }
        }
        if is_replay {
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.label(egui::RichText::new("REPLAY").font(FontId::monospace(8.0)).color(CAUT_AMBER));
            });
        }
    });

    // Optional inline symbol-legend popover (also houses dev provenance & reload button out of the flight deck)
    if vp.legend_open {
        let lr = ui.available_rect_before_wrap();
        egui::Area::new(ui.id().with(("sch_legend", domain.slug())))
            .order(egui::Order::Foreground)
            .fixed_pos(Pos2::new((lr.left() + 4.0).max(8.0), (lr.top() + 4.0).max(8.0)))
            .interactable(true)
            .show(ui.ctx(), |ui| {
                Frame::NONE
                    .fill(BG_VOID)
                    .stroke(Stroke::new(1.0, BORDER_STRONG))
                    .corner_radius(RADIUS)
                    .inner_margin(Margin::same(6))
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.label(egui::RichText::new("SYMBOL / STATE KEY").font(FontId::monospace(9.0)).color(ACT_CYAN));
                            if sharp_button(ui, "RLD", false, TEXT_SECONDARY, 28.0, 14.0).clicked() {
                                reload_requested = true;
                            }
                            if sharp_button(ui, "X", false, TEXT_SECONDARY, 18.0, 14.0).clicked() {
                                vp.legend_open = false;
                            }
                        });
                        ui.add_space(3.0);
                        ui.label(egui::RichText::new("NO: hollow/bar  NC: filled  HT: trace htr  C!=S: cmd!=sw").font(FontId::monospace(8.0)).color(LABEL_WHITE));
                        ui.label(egui::RichText::new("LOX[CYN]  CH4[GRN]  GHe[SLT]  VENT[DASH]  SIG[DOT]").font(FontId::monospace(8.0)).color(TEXT_SECONDARY));
                        ui.label(egui::RichText::new("28V[STL]  12V[CYN]  5V[GRN]  3.3V[NEU]  PYRO[AMB]").font(FontId::monospace(8.0)).color(TEXT_SECONDARY));
                        ui.label(egui::RichText::new("HOP: jump cross  DOT: tee joint  XX: unpowered/invalid").font(FontId::monospace(8.0)).color(CAUT_AMBER));
                        ui.separator();
                        ui.label(
                            egui::RichText::new(format!(
                                "{} · FSW {} · {} · {}",
                                schematics.craft_id.to_ascii_uppercase(),
                                fsw_badge,
                                schematics.source.short_label(),
                                schematics.rev,
                            ))
                            .font(FontId::monospace(7.8))
                            .color(DIM_NEUTRAL),
                        );
                    });
            });
    }

    // 2. Allocate interactive canvas & auto-fit on first paint, viewport resize, or layer change
    let (canvas_rect, resp) = ui.allocate_exact_size(Vec2::new(w, height), Sense::click_and_drag());
    let cur_sz = canvas_rect.size();
    if !vp.auto_fitted
        || vp.last_layer != vp.active_layer
        || (cur_sz.x - vp.last_view_size.x).abs() > 8.0
        || (cur_sz.y - vp.last_view_size.y).abs() > 8.0
    {
        vp.fit_to_canvas(diagram, cur_sz);
        vp.last_view_size = cur_sz;
    }
    if resp.dragged() {
        vp.pan += resp.drag_delta();
    }
    if resp.hovered() {
        let scroll = ui.ctx().input(|i| i.raw_scroll_delta.y);
        if scroll.abs() > 0.1 {
            let old_z = vp.zoom;
            vp.zoom = (vp.zoom + scroll * 0.0014).clamp(0.40, 2.5);
            if let Some(hp_pos) = ui.ctx().input(|i| i.pointer.hover_pos()) {
                let rel = hp_pos - canvas_rect.min - vp.pan;
                let ratio = vp.zoom / old_z.max(0.01);
                vp.pan -= rel * (ratio - 1.0);
            }
        }
    }

    let p = ui.painter_at(canvas_rect);
    p.rect_filled(canvas_rect, CornerRadius::ZERO, BG_VOID);
    p.rect_stroke(canvas_rect, CornerRadius::ZERO, Stroke::new(1.0, BORDER_HAIRLINE), StrokeKind::Inside);

    // Subtle pixel-snapped drafting grid
    let step = (diagram.grid_step * 4.0 * vp.zoom).max(16.0);
    let gcol = Color32::from_rgba_unmultiplied(0x16, 0x1E, 0x2B, 145);
    let mut gx = canvas_rect.left() + vp.pan.x.rem_euclid(step);
    while gx < canvas_rect.right() {
        let sx = snap(gx, ppp);
        p.line_segment([Pos2::new(sx, canvas_rect.top()), Pos2::new(sx, canvas_rect.bottom())], Stroke::new(1.0, gcol));
        gx += step;
    }
    let mut gy = canvas_rect.top() + vp.pan.y.rem_euclid(step);
    while gy < canvas_rect.bottom() {
        let sy = snap(gy, ppp);
        p.line_segment([Pos2::new(canvas_rect.left(), sy), Pos2::new(canvas_rect.right(), sy)], Stroke::new(1.0, gcol));
        gy += step;
    }

    let to_screen = |pt: [f32; 2]| -> Pos2 {
        snap_pos(
            Pos2::new(
                canvas_rect.left() + vp.pan.x + pt[0] * vp.zoom,
                canvas_rect.top() + vp.pan.y + pt[1] * vp.zoom,
            ),
            ppp,
        )
    };

    // Zero-alloc live evaluation + energization/flow propagation into stack arrays
    let mut live_nodes = [LiveNodeData::default(); MAX_DIAGRAM_NODES];
    let n_nodes = diagram.nodes.len().min(MAX_DIAGRAM_NODES);
    for i in 0..n_nodes {
        let bind = bindings.nodes.get(i).copied().unwrap_or_default();
        live_nodes[i] = evaluate_node(&diagram.nodes[i], &bind, sys, throttle);
    }
    let mut edge_energized = [true; 256];
    let mut edge_flow = [false; 256];
    let comm_link_live = !sys.comms.earth_occulted && sys.comms.dsn.link_margin_db > -20.0;
    propagate_energization_and_flow(
        diagram,
        &bindings.edge_status_binds,
        comm_link_live,
        &mut live_nodes,
        &mut edge_energized,
        &mut edge_flow,
    );

    let layer_all = vp.active_layer == "ALL";
    let layer_match = |lyr: &str| layer_all || lyr == "ALL" || lyr == vp.active_layer;

    // 3. Swimlane background frames (title pills are painted AFTER edges so borders/wires never bisect letters)
    for sw in &diagram.swimlanes {
        if !layer_match(&sw.layer) && !layer_all {
            continue;
        }
        let r = Rect::from_min_max(to_screen([sw.rect[0], sw.rect[1]]), to_screen([sw.rect[0] + sw.rect[2], sw.rect[1] + sw.rect[3]]));
        p.rect_filled(r, CornerRadius::ZERO, Color32::from_rgba_unmultiplied(0x10, 0x16, 0x1F, 120));
        p.rect_stroke(r, CornerRadius::ZERO, Stroke::new(1.0, Color32::from_rgb(0x24, 0x30, 0x40)), StrokeKind::Inside);
    }

    // 4. Orthogonal edges with hop arcs & active-only flow chevrons
    //    When a non-ALL layer filter is active, replace long floating trunk drops from hidden nodes
    //    with crisp 14 px labeled port stubs right at the visible destination node.
    for (ei, e) in diagram.edges.iter().enumerate() {
        let visible = layer_match(&e.def.layer);
        if !visible {
            continue;
        }
        let en = if ei < 256 { edge_energized[ei] } else { true };
        let fl = if ei < 256 { edge_flow[ei] } else { false };
        let hl = e.from_node_idx.and_then(|u| diagram.nodes.get(u)).is_some_and(|n| cross_probe.is_highlighted(&n.def.id))
            && e.to_node_idx.and_then(|v| diagram.nodes.get(v)).is_some_and(|n| cross_probe.is_highlighted(&n.def.id));

        if !layer_all {
            let from_vis = e.from_node_idx.and_then(|u| diagram.nodes.get(u)).is_some_and(|n| layer_match(&n.def.layer));
            let to_vis = e.to_node_idx.and_then(|v| diagram.nodes.get(v)).is_some_and(|n| layer_match(&n.def.layer));
            if !from_vis && !to_vis {
                continue;
            }
            if !from_vis && to_vis {
                if let Some(last_seg) = e.segments.last() {
                    let b = to_screen(last_seg.1);
                    let a_full = to_screen(last_seg.0);
                    let dir = (a_full - b).normalized();
                    if dir.length_sq() > 0.25 {
                        let stub_a = b + dir * (12.0 * vp.zoom).clamp(9.0, 18.0);
                        let col = if hl {
                            ACT_CYAN
                        } else if !en {
                            DIM_NEUTRAL.gamma_multiply(0.55)
                        } else {
                            crate::schematics::symbols::line_class_color(e.def.line_class)
                        };
                        p.line_segment([stub_a, b], Stroke::new(1.2, col));
                        p.circle_filled(stub_a, (2.2 * vp.zoom).clamp(1.6, 3.2), col);
                        if let Some(src) = e.from_node_idx.and_then(|u| diagram.nodes.get(u)) {
                            let short_src = src.def.label.split_whitespace().next().unwrap_or(&src.def.id);
                            let sg = p.layout_no_wrap(short_src.to_owned(), FontId::monospace((6.2 * vp.zoom).clamp(5.6, 8.2)), col);
                            let mid_y = 0.5 * (stub_a.y + b.y);
                            let sr = Align2::LEFT_CENTER.anchor_size(Pos2::new(stub_a.x + 4.0, mid_y), sg.size()).expand2(Vec2::new(2.0, 0.8));
                            p.rect_filled(sr, CornerRadius::same(1), BG_VOID.gamma_multiply(0.92));
                            p.galley(sr.center() - sg.size() * 0.5, sg, col);
                        }
                    }
                }
                continue;
            }
            if from_vis && !to_vis {
                continue;
            }
        }

        paint_edge(
            &p,
            &e.segments,
            &e.hops,
            e.def.line_class,
            en,
            fl,
            hl,
            e.def.arrow,
            e.def.tag.as_deref(),
            now_s,
            to_screen,
            vp.zoom,
        );
    }

    // 5. Explicit T-junction dots (only when incident to at least one fully visible edge)
    for j in &diagram.junctions {
        if !layer_all {
            let incident = diagram.edges.iter().any(|e| {
                if !layer_match(&e.def.layer) {
                    return false;
                }
                let from_vis = e.from_node_idx.and_then(|u| diagram.nodes.get(u)).is_some_and(|n| layer_match(&n.def.layer));
                let to_vis = e.to_node_idx.and_then(|v| diagram.nodes.get(v)).is_some_and(|n| layer_match(&n.def.layer));
                if !from_vis || !to_vis {
                    return false;
                }
                e.segments.iter().any(|(a, b)| {
                    let min_x = a[0].min(b[0]) - 1.0;
                    let max_x = a[0].max(b[0]) + 1.0;
                    let min_y = a[1].min(b[1]) - 1.0;
                    let max_y = a[1].max(b[1]) + 1.0;
                    let in_box = j.pos[0] >= min_x && j.pos[0] <= max_x && j.pos[1] >= min_y && j.pos[1] <= max_y;
                    if !in_box {
                        return false;
                    }
                    ((a[0] - b[0]).abs() < 0.5 && (j.pos[0] - a[0]).abs() < 1.0)
                        || ((a[1] - b[1]).abs() < 0.5 && (j.pos[1] - a[1]).abs() < 1.0)
                })
            });
            if !incident {
                continue;
            }
        }
        let c = to_screen(j.pos);
        let col = crate::schematics::symbols::line_class_color(j.line_class);
        p.circle_filled(c, (2.4 * vp.zoom).clamp(1.6, 3.8), col);
    }

    // 6. Swimlane header opaque padded pills (zero rectangle borders or wires bisecting title letters)
    for sw in &diagram.swimlanes {
        if !layer_match(&sw.layer) && !layer_all {
            continue;
        }
        let r = Rect::from_min_max(to_screen([sw.rect[0], sw.rect[1]]), to_screen([sw.rect[0] + sw.rect[2], sw.rect[1] + sw.rect[3]]));
        let fs = (7.2 * vp.zoom).clamp(6.4, 9.5);
        let g = p.layout_no_wrap(sw.label.clone(), FontId::monospace(fs), TEXT_SECONDARY);
        let pill_pos = Pos2::new(r.left() + 6.0, r.top());
        let pill_r = Align2::LEFT_CENTER
            .anchor_size(pill_pos, g.size())
            .expand2(Vec2::new(4.0, 1.5));
        p.rect_filled(pill_r, CornerRadius::same(1), BG_VOID);
        p.rect_stroke(pill_r, CornerRadius::same(1), Stroke::new(0.8, Color32::from_rgb(0x24, 0x30, 0x40)), StrokeKind::Inside);
        p.galley(pill_r.center() - g.size() * 0.5, g, TEXT_SECONDARY);
    }

    // 7. Symbols + click cross-probing + hover tooltip
    let hover_pos = ui.ctx().input(|i| i.pointer.hover_pos());
    let click_pos = if resp.clicked() { resp.interact_pointer_pos() } else { None };
    let mut hovered_idx: Option<usize> = None;

    let nozzle_temps = &sys.nozzle_thermal.temp_k;
    for i in 0..n_nodes {
        let nd = &diagram.nodes[i];
        if !layer_match(&nd.def.layer) {
            continue;
        }
        let sr = Rect::from_min_max(to_screen([nd.rect[0], nd.rect[1]]), to_screen([nd.rect[2], nd.rect[3]]));
        if !sr.intersects(canvas_rect) {
            continue;
        }
        let ld = &live_nodes[i];
        let highlighted = cross_probe.is_highlighted(&nd.def.id);
        let sub_tag = nd.def.params.get("sub").map(String::as_str)
            .or_else(|| nd.def.params.get("tag").map(String::as_str))
            .or_else(|| nd.def.params.get("term").map(String::as_str))
            .unwrap_or("");
        let inp = SymbolDrawInput {
            kind: nd.def.symbol,
            rect: sr,
            orient_deg: nd.def.orient,
            state: ld.state,
            label: &nd.def.label,
            line1: ld.line1.as_str(),
            line2: ld.line2.as_str(),
            fill_frac: ld.fill_frac,
            slosh_tilt: ld.slosh_tilt,
            slosh_phase: (now_s * 1.6) as f32,
            cmd_open: ld.cmd_open,
            sw_open: ld.sw_open,
            normally_open: ld.normally_open,
            heater_on: ld.heater_on,
            hazard_guarded: nd.def.hazard_guarded,
            highlighted,
            zoom: vp.zoom,
            ppp,
            nozzle_temps,
            sub_tag,
        };
        paint_symbol(&p, &inp);

        if let Some(hp_pos) = hover_pos {
            if canvas_rect.contains(hp_pos) && sr.contains(hp_pos) {
                hovered_idx = Some(i);
            }
        }
        if let Some(cp) = click_pos {
            if sr.contains(cp) {
                let b = bindings.nodes.get(i).copied().unwrap_or_default();
                cross_probe.select_node(diagram, i, b.hw_target);
                if b.control != ResolvedControl::None {
                    if nd.def.hazard_guarded {
                        vp.armed_node_idx = Some(i);
                        vp.armed_until_s = now_s + 5.0;
                    } else {
                        pending_control = Some(b.control);
                    }
                }
            }
        }
    }

    // 8. 2-step 45° hazard-tape confirmation bar for clicked guarded control
    if let Some(a_idx) = vp.armed_node_idx {
        if now_s > vp.armed_until_s || a_idx >= n_nodes {
            vp.armed_node_idx = None;
        } else {
            let nd = &diagram.nodes[a_idx];
            let b = bindings.nodes.get(a_idx).copied().unwrap_or_default();
            let hz_resp = Frame::NONE
                .fill(BG_PANEL)
                .inner_margin(Margin::symmetric(8, 5))
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 5.0;
                        ui.label(
                            egui::RichText::new(format!("CONFIRM {}", nd.def.label))
                                .font(FontId::monospace(8.5))
                                .color(HAZARD_YELLOW),
                        );
                        if sharp_button(ui, "EXEC", true, WARN_RED, 40.0, 15.0).clicked() {
                            pending_control = Some(b.control);
                            vp.armed_node_idx = None;
                        }
                        if sharp_button(ui, "SAFE", false, TEXT_SECONDARY, 38.0, 15.0).clicked() {
                            vp.armed_node_idx = None;
                        }
                    });
                });
            paint_hazard_tape_border(ui.painter(), hz_resp.response.rect, 5.0);
        }
    }

    // 9. Flight-deck terse hover tooltip: ID | VAL | RAIL | BUS | CMD/SW | BIND
    if let Some(hi) = hovered_idx {
        let nd = &diagram.nodes[hi];
        let ld = &live_nodes[hi];
        let cmd_sw = match (ld.cmd_open, ld.sw_open) {
            (Some(c), Some(s)) => {
                if c == s {
                    if c { "C:O S:O" } else { "C:C S:C" }
                } else {
                    "C!=S"
                }
            }
            _ => "--",
        };
        let tip = format!(
            "{} | {} | {} | {} | {} | {}",
            nd.def.id,
            if ld.tooltip_val.as_str().is_empty() { state_style(ld.state).badge } else { ld.tooltip_val.as_str() },
            ld.rail_tag,
            ld.bus_tag,
            cmd_sw,
            nd.def.bind
        );
        egui::show_tooltip_text(ui.ctx(), ui.layer_id(), ui.id().with("sch_tip"), tip);
    }

    // Suppress unused warnings on re-exported helper
    let _ = (SymbolState::NominalIdle, NOM_GREEN, draw_symbol_legend_sheet as fn(&mut Ui, Rect));

    SchematicCanvasResult {
        reload_requested,
        pending_control,
    }
}

pub fn apply_schematic_control(res: &SchematicCanvasResult, sys: &mut VehicleSystemsState) {
    if let Some(ctrl) = res.pending_control {
        execute_control(ctrl, sys);
    }
}
