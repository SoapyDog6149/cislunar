//! Phase 14a.3 Standards-Compliant Parametric Schematics (`PROP`, `ELEC`, `BUS`, `COMM`).

pub mod binding;
pub mod renderer;
pub mod symbols;

pub use binding::{
    compile_bindings, evaluate_node, execute_control, propagate_energization_and_flow,
    resolve_bind, resolve_control, CompiledBindings, LiveNodeData, ResolvedBind, ResolvedControl,
};
pub use renderer::{
    apply_schematic_control, draw_schematic_canvas, CrossProbeState, SchematicCanvasResult,
    SchematicViewportState, SchematicsCache,
};
pub use symbols::{
    draw_symbol_legend_sheet, line_class_color, line_class_dash, nozzle_ring_color, paint_edge,
    paint_symbol, snap, snap_pos, snap_rect, state_style, StateGlyph, StrokeStyle, SymbolDrawInput,
    SymbolState, SymbolStyle,
};

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeSet;
    use std::path::Path;
    use sim::craft::CraftPackage;
    use sim::schematics::{load_or_generate_for_craft, SchematicDomain};

    #[test]
    fn every_symbol_state_has_distinct_non_color_signature() {
        let mut sigs = BTreeSet::new();
        for s in SymbolState::ALL {
            let st = state_style(s);
            let sig = (st.stroke_style as u8, st.glyph as u8, st.badge);
            assert!(
                sigs.insert(sig),
                "duplicate non-color signature for SymbolState::{s:?}: {sig:?}"
            );
        }
        assert_eq!(sigs.len(), SymbolState::ALL.len());
    }

    #[test]
    fn cw_alert_jump_and_cross_probe_propagate_downstream() {
        let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../crafts/nova_c");
        let pkg = CraftPackage::load_from_dir(&dir).expect("load nova_c");
        let sch = load_or_generate_for_craft(&pkg).expect("load nova_c schematics");
        let idx = sch
            .prop
            .find_node_idx("copv_he")
            .expect("copv_he node present in prop");
        let mut cp = CrossProbeState::default();
        cp.focus_request = Some((SchematicDomain::Prop, "copv_he".to_owned()));
        cp.select_node(&sch.prop, idx, None);
        assert_eq!(cp.selected_id.as_deref(), Some("copv_he"));
        assert!(cp.is_highlighted("copv_he"));
        assert!(
            cp.is_highlighted("reg_he_press") && cp.is_highlighted("lox_main"),
            "cross-probe BFS must propagate downstream from copv_he through reg_he_press to lox_main, got {:?}",
            cp.downstream_ids
        );
    }
}
