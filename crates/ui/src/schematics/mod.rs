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
    SchematicViewportState, SchematicsCache, MIN_LEGIBLE_SIDEBAR_ZOOM,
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

    fn collect_shape_texts(shape: &egui::Shape, out: &mut Vec<String>) {
        match shape {
            egui::Shape::Text(t) => out.push(t.galley.job.text.clone()),
            egui::Shape::Vec(v) => {
                for s in v {
                    collect_shape_texts(s, out);
                }
            }
            _ => {}
        }
    }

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

    #[test]
    fn operational_schematic_header_strips_dev_provenance_strings() {
        let forbidden = [
            "schematics.toml",
            "CUSTOM:",
            "INHERIT:",
            "AUTO-GEN",
            "REV 14A3",
            "REV AUTO",
            "| LIVE",
        ];
        let base = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../crafts");
        let crafts = ["nova_c", "nova_c_yocto", "apollo_lm_block2"];
        let ctx = egui::Context::default();
        crate::theme::apply_theme(&ctx);

        for craft_id in crafts {
            let pkg = CraftPackage::load_from_dir(&base.join(craft_id)).expect("load craft");
            let sys = sim::systems::VehicleSystemsState::from_craft_package(
                &pkg,
                sim::systems::RealismPreset::Realistic,
                true,
                true,
            );
            let sch = load_or_generate_for_craft(&pkg).expect("load/gen schematics");
            for domain in [
                SchematicDomain::Prop,
                SchematicDomain::Elec,
                SchematicDomain::Bus,
                SchematicDomain::Comm,
            ] {
                let diag = sch.diagram(domain);
                let compiled = compile_bindings(diag, &sys);
                let mut vp = SchematicViewportState::default();
                let mut cp = CrossProbeState::default();
                let raw = egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::Vec2::new(800.0, 500.0))),
                    ..Default::default()
                };
                let full = ctx.run(raw, |ctx| {
                    egui::CentralPanel::default().show(ctx, |ui| {
                        draw_schematic_canvas(
                            ui,
                            domain,
                            &sch,
                            &compiled,
                            &sys,
                            &mut vp,
                            &mut cp,
                            300.0,
                            0.0,
                            10.0,
                            false,
                            true,
                        );
                    });
                });
                let mut texts = Vec::new();
                for cs in &full.shapes {
                    collect_shape_texts(&cs.shape, &mut texts);
                }
                for txt in &texts {
                    for bad in forbidden {
                        assert!(
                            !txt.contains(bad),
                            "Forbidden dev/provenance string {bad:?} rendered in {craft_id}/{domain:?} operational view: {txt:?}"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn narrow_sidebar_enforces_min_legible_zoom_and_layer_filter_repacks() {
        let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../crafts/nova_c");
        let pkg = CraftPackage::load_from_dir(&dir).expect("load nova_c");
        let sch = load_or_generate_for_craft(&pkg).expect("load nova_c schematics");

        // 1. Narrow sidebar (340x200) must never squash dense PROP/ELEC diagrams below MIN_LEGIBLE_SIDEBAR_ZOOM.
        for domain in [SchematicDomain::Prop, SchematicDomain::Elec] {
            let mut vp = SchematicViewportState::default();
            vp.fit_to_canvas(sch.diagram(domain), egui::Vec2::new(340.0, 200.0));
            assert!(
                vp.zoom >= MIN_LEGIBLE_SIDEBAR_ZOOM - 1e-4,
                "{domain:?} sidebar zoom {:.3} fell below legible floor {:.2}",
                vp.zoom,
                MIN_LEGIBLE_SIDEBAR_ZOOM
            );
        }

        // 2. Filtering BUS to ACT/VLV must repack visible bounds tightly and zoom in cleanly vs ALL.
        let mut vp_all = SchematicViewportState::default();
        vp_all.active_layer = "ALL".to_owned();
        let (all_min, all_max) = vp_all.visible_bounds(&sch.bus);
        vp_all.fit_to_canvas(&sch.bus, egui::Vec2::new(720.0, 240.0));

        let mut vp_act = SchematicViewportState::default();
        vp_act.active_layer = "ACT/VLV".to_owned();
        let (act_min, act_max) = vp_act.visible_bounds(&sch.bus);
        vp_act.fit_to_canvas(&sch.bus, egui::Vec2::new(720.0, 240.0));

        let all_h = all_max[1] - all_min[1];
        let act_h = act_max[1] - act_min[1];
        assert!(
            act_h < all_h * 0.65,
            "ACT/VLV layer filter must repack vertical bounds tightly: act_h={act_h:.1} vs all_h={all_h:.1}"
        );
        assert!(
            vp_act.zoom > vp_all.zoom * 1.15,
            "ACT/VLV filtered zoom ({:.3}) must zoom in cleanly vs ALL ({:.3})",
            vp_act.zoom,
            vp_all.zoom
        );
    }
}
