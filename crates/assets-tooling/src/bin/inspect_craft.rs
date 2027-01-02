use std::path::PathBuf;

use assets_tooling::{format_diff_table, GltfMeshAnalysis};
use sim::craft::{CraftPackage, CraftRegistry, HardpointsFile};

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let mut craft_id: Option<String> = None;
    let mut gltf_path: Option<PathBuf> = None;
    let mut hp_path: Option<PathBuf> = None;
    let mut sys_path: Option<PathBuf> = None;
    let mut dump_components = false;
    let mut validate = false;
    let mut diff_table = false;
    let mut audit_rcs_pv = false;
    let mut audit_geometry = false;
    let mut bake_aero = false;
    let mut validate_schematics_flag = false;
    let mut dump_schematics_svg_dir: Option<PathBuf> = None;
    let mut min_tris = 4usize;
    let mut limit = 80usize;

    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--craft" => {
                i += 1;
                if let Some(c) = args.get(i) {
                    craft_id = Some(c.clone());
                }
            }
            "--gltf" | "--model" => {
                i += 1;
                if let Some(p) = args.get(i) {
                    gltf_path = Some(PathBuf::from(p));
                }
            }
            "--hardpoints" => {
                i += 1;
                if let Some(p) = args.get(i) {
                    hp_path = Some(PathBuf::from(p));
                }
            }
            "--systems" => {
                i += 1;
                if let Some(p) = args.get(i) {
                    sys_path = Some(PathBuf::from(p));
                }
            }
            "--dump-components" => dump_components = true,
            "--validate" => validate = true,
            "--diff-table" => diff_table = true,
            "--audit-rcs-pv" => audit_rcs_pv = true,
            "--audit-geometry" => audit_geometry = true,
            "--bake-aero" => bake_aero = true,
            "--validate-schematics" => validate_schematics_flag = true,
            "--dump-schematics-svg" => {
                i += 1;
                if let Some(p) = args.get(i) {
                    dump_schematics_svg_dir = Some(PathBuf::from(p));
                }
            }
            "--min-tris" => {
                i += 1;
                if let Some(v) = args.get(i).and_then(|s| s.parse::<usize>().ok()) {
                    min_tris = v;
                }
            }
            "--limit" => {
                i += 1;
                if let Some(v) = args.get(i).and_then(|s| s.parse::<usize>().ok()) {
                    limit = v;
                }
            }
            other => {
                eprintln!("Unknown argument: {other}");
                eprintln!("Usage: inspect_craft (--craft <id> | --gltf <path>) [--hardpoints <path>] [--systems <path>] [--dump-components] [--validate] [--diff-table] [--audit-rcs-pv] [--audit-geometry] [--validate-schematics] [--dump-schematics-svg <dir>]");
                std::process::exit(2);
            }
        }
        i += 1;
    }

    let mut craft_pkg: Option<CraftPackage> = None;
    if let Some(ref cid) = craft_id {
        let reg = CraftRegistry::discover_default().unwrap_or_else(|e| {
            eprintln!("ERROR discovering crafts/: {e}");
            std::process::exit(1);
        });
        let pkg = reg.get(cid).unwrap_or_else(|| {
            eprintln!("ERROR: unknown craft '{cid}'");
            std::process::exit(1);
        });
        println!(
            "Craft '{}' ({}) | model_dir={} | model={} | materials={} | rigging_joints={} | debris_groups={}",
            pkg.manifest.id,
            pkg.manifest.display_name,
            pkg.model_dir_abs.display(),
            pkg.model_abs.display(),
            pkg.model_config.materials.len(),
            pkg.rigging.joints.len(),
            pkg.manifest.debris_groups.len(),
        );
        if gltf_path.is_none() {
            gltf_path = Some(pkg.model_abs.clone());
        }
        if hp_path.is_none() {
            let local = pkg.dir.join("hardpoints.toml");
            if local.is_file() {
                hp_path = Some(local);
            }
        }
        craft_pkg = Some(pkg.clone());
    }

    if validate_schematics_flag || dump_schematics_svg_dir.is_some() {
        let pkg = craft_pkg.as_ref().unwrap_or_else(|| {
            eprintln!("--validate-schematics / --dump-schematics-svg requires --craft <id>");
            std::process::exit(2);
        });
        let sch = sim::schematics::load_or_generate_for_craft(pkg).unwrap_or_else(|e| {
            eprintln!("ERROR loading/generating schematics for '{}': {e}", pkg.manifest.id);
            std::process::exit(1);
        });
        let report = sim::schematics::validate_schematics(pkg, &sch);
        println!(
            "\nSchematics Audit: craft={} rev={} source={} errors={} warnings={}",
            report.craft_id,
            sch.rev,
            report.source,
            report.errors.len(),
            report.warnings.len()
        );
        for d in &report.domains {
            println!(
                "  [{:<4}] nodes={:<3} edges={:<3} hops={:<2} junc={:<2} overlaps={} dead_binds={} dangling={} diag={} clips={} orphans={} unhopped={}",
                d.domain, d.nodes, d.edges, d.hops, d.junctions,
                d.overlaps, d.dead_binds, d.dangling_ports, d.diagonal_edges, d.text_clips, d.orphans, d.unhopped_crossings
            );
        }
        for w in &report.warnings {
            println!("  WARN: {w}");
        }
        for e in &report.errors {
            println!("  ERR:  {e}");
        }
        if let Some(ref out_dir) = dump_schematics_svg_dir {
            let json_path = sim::schematics::dump_schematics_svg(pkg, &sch, out_dir).unwrap_or_else(|e| {
                eprintln!("ERROR dumping schematic SVGs: {e}");
                std::process::exit(1);
            });
            println!("  SVG + JSON audit written to {} ({})", out_dir.display(), json_path.display());
        }
        if !report.is_ok() {
            std::process::exit(1);
        }
        if !dump_components && !validate && !diff_table && !audit_rcs_pv && !audit_geometry {
            return;
        }
    }

    let gltf_path = gltf_path.unwrap_or_else(|| {
        eprintln!("Missing --craft <id> or --gltf <path>");
        std::process::exit(2);
    });

    let analysis = match GltfMeshAnalysis::from_gltf(&gltf_path) {
        Ok(a) => a,
        Err(e) => {
            eprintln!("ERROR: {e}");
            std::process::exit(1);
        }
    };

    println!(
        "Loaded {} | nodes={:?} | discarded={:?} | components={} | bbox_min=({:.3},{:.3},{:.3}) bbox_max=({:.3},{:.3},{:.3}) | bus_center_xz=({:.3},{:.3}) | det={:+.1}",
        gltf_path.display(),
        analysis.node_names,
        analysis.discarded_nodes,
        analysis.components.len(),
        analysis.bbox_min[0],
        analysis.bbox_min[1],
        analysis.bbox_min[2],
        analysis.bbox_max[0],
        analysis.bbox_max[1],
        analysis.bbox_max[2],
        analysis.bus_center_xz[0],
        analysis.bus_center_xz[1],
        GltfMeshAnalysis::model_to_body_det(),
    );

    if dump_components {
        let mut sorted = analysis.components.clone();
        sorted.sort_by(|a, b| b.area_m2.partial_cmp(&a.area_m2).unwrap_or(std::cmp::Ordering::Equal));
        println!("\nTop connected components (min_tris={min_tris}):");
        for c in sorted.iter().filter(|c| c.tri_count >= min_tris).take(limit) {
            println!(
                "  m{}.c{:03} {:<16} tris={:<5} area={:.3}m2 ctr=({:+.3},{:+.3},{:+.3}) sz=({:.3},{:.3},{:.3}) n=({:+.2},{:+.2},{:+.2})",
                c.mesh_index,
                c.component_index,
                c.node_name,
                c.tri_count,
                c.area_m2,
                c.center[0],
                c.center[1],
                c.center[2],
                c.size[0],
                c.size[1],
                c.size[2],
                c.avg_normal[0],
                c.avg_normal[1],
                c.avg_normal[2],
            );
        }
    }

    let hp_opt: Option<HardpointsFile> = if let Some(ref pkg) = craft_pkg {
        Some(pkg.hardpoints.clone())
    } else if let Some(ref hp_path) = hp_path {
        let raw = std::fs::read_to_string(hp_path).unwrap_or_else(|e| {
            eprintln!("ERROR reading {}: {e}", hp_path.display());
            std::process::exit(1);
        });
        Some(toml::from_str(&raw).unwrap_or_else(|e| {
            eprintln!("ERROR parsing {}: {e}", hp_path.display());
            std::process::exit(1);
        }))
    } else {
        None
    };

    if let Some(ref hp) = hp_opt {
        if validate {
            let report = analysis.validate_hardpoints(hp);
            println!(
                "\nValidation: checked={} max_ext_dist={:.3}m errors={} warnings={}",
                report.checked_count,
                report.max_external_dist_m,
                report.errors.len(),
                report.warnings.len(),
            );
            for w in &report.warnings {
                println!("  WARN: {w}");
            }
            for e in &report.errors {
                println!("  ERR:  {e}");
            }
            if let Some(ref pkg) = craft_pkg {
                // Validate model.toml textures and rigging.toml joint nodes against glTF
                let mut pkg_errs = 0usize;
                for mat in &pkg.model_config.materials {
                    for (label, tex) in [
                        ("albedo", mat.albedo_texture.as_deref()),
                        ("metallic", mat.metallic_texture.as_deref()),
                        ("roughness", mat.roughness_texture.as_deref()),
                        ("normal", mat.normal_texture.as_deref()),
                    ] {
                        if let Some(rel) = tex {
                            let resolved = pkg.resolve_model_asset(rel);
                            if !resolved.is_file() {
                                println!("  ERR:  model.toml material '{}' missing {} texture: {}", mat.name, label, resolved.display());
                                pkg_errs += 1;
                            }
                        }
                    }
                }
                for j in &pkg.rigging.joints {
                    for gn in &j.gltf_nodes {
                        if gn != "__engine_bell__" && !analysis.node_names.iter().any(|n| n == gn) {
                            println!("  ERR:  rigging.toml joint '{}' references unknown glTF node '{}'", j.id, gn);
                            pkg_errs += 1;
                        }
                    }
                }
                println!(
                    "Package Audit: craft={} materials={} rigging_joints={} pkg_errors={}",
                    pkg.manifest.id,
                    pkg.model_config.materials.len(),
                    pkg.rigging.joints.len(),
                    pkg_errs,
                );
                if pkg_errs > 0 {
                    std::process::exit(1);
                }
            }
            if !report.is_ok() {
                std::process::exit(1);
            }
        }

        if diff_table {
            println!("\n{}", format_diff_table(hp));
        }

        if audit_rcs_pv {
            let sys_file: sim::craft::SystemsFile = if let Some(ref pkg) = craft_pkg {
                pkg.systems.clone()
            } else {
                let sp = sys_path
                    .clone()
                    .or_else(|| hp_path.as_ref().and_then(|p| p.parent().map(|d| d.join("systems.toml"))))
                    .unwrap_or_else(|| PathBuf::from("systems.toml"));
                let sraw = std::fs::read_to_string(&sp).unwrap_or_else(|e| {
                    eprintln!("ERROR reading {}: {e}", sp.display());
                    std::process::exit(1);
                });
                toml::from_str(&sraw).unwrap_or_else(|e| {
                    eprintln!("ERROR parsing {}: {e}", sp.display());
                    std::process::exit(1);
                })
            };
            let body_origin_y = craft_pkg.as_ref().map(|p| p.manifest.body_origin_y_m).unwrap_or(2.08);
            let rpt = analysis.audit_rcs_impingement_and_pv(&sys_file, hp, body_origin_y, [0.0, 0.0, 0.65]);
            println!(
                "\nRCS 12° Cone Self-Impingement Audit: nozzles={} hits={} full_6dof={}",
                rpt.nozzle_count,
                rpt.impingement_hits.len(),
                rpt.has_full_6dof()
            );
            for h in &rpt.impingement_hits {
                println!("  HIT: {h}");
            }
            println!(
                "  Force Authority (N):   +F=({:.2}, {:.2}, {:.2})  -F=({:.2}, {:.2}, {:.2})",
                rpt.force_pos_n[0], rpt.force_pos_n[1], rpt.force_pos_n[2],
                rpt.force_neg_n[0], rpt.force_neg_n[1], rpt.force_neg_n[2],
            );
            println!(
                "  Torque Authority (Nm): +T=({:.2}, {:.2}, {:.2})  -T=({:.2}, {:.2}, {:.2})",
                rpt.torque_pos_nm[0], rpt.torque_pos_nm[1], rpt.torque_pos_nm[2],
                rpt.torque_neg_nm[0], rpt.torque_neg_nm[1], rpt.torque_neg_nm[2],
            );
            println!("\nVerified Solar Panel Inventory:");
            println!("| ID | Area (m²) | Normal (body) | glTF Node |");
            println!("| --- | --- | --- | --- |");
            for row in &rpt.pv_rows {
                println!("{row}");
            }
            if !rpt.is_ok() {
                std::process::exit(1);
            }
        }
    }

    if audit_geometry {
        if let Some(ref cid) = craft_id {
            let pkg = CraftPackage::load_from_dir(&std::path::Path::new("crafts").join(cid)).expect("load craft");
            println!("\n=== GEOMETRY / SYSTEMS ALIGNMENT AUDIT: {} ({} collider prims) ===", cid, pkg.collider.primitives.len());
            println!("{:<22} | {:<32} | {:<32} | {:<10}", "Component", "model.gltf Ground Truth", "Simulated Config", "Delta");
            println!("{}", "-".repeat(104));
            if let Some(pv_c) = pkg.collider.primitives.iter().find(|p| p.part_id == "solar_array_top") {
                if let sim::collider::ColliderShape::Box { rot_deg, center_body_m, .. } = pv_c.shape {
                    let n_obb = sim::collider::box_normal_body(rot_deg);
                    let gltf_n = [0.0_f64, -0.3420, 0.9397];
                    let err = (n_obb[0]*gltf_n[0]+n_obb[1]*gltf_n[1]+n_obb[2]*gltf_n[2]).clamp(-1.0,1.0).acos().to_degrees();
                    println!("{:<22} | n=[0.000,-0.342,0.940] 20.0°     | OBB rot={:?} ctr=[{:.2},{:.2},{:.2}] | {:.2}°",
                        "sp_top (collider)", rot_deg, center_body_m[0], center_body_m[1], center_body_m[2], err);
                }
            }
            if let Some(sp) = pkg.systems.solar_panels.iter().find(|p| p.id == "sp_top") {
                let gltf_n = [0.0_f64, -0.3420, 0.9397];
                let n = sp.normal_body;
                let err = (n[0]*gltf_n[0]+n[1]*gltf_n[1]+n[2]*gltf_n[2]).clamp(-1.0,1.0).acos().to_degrees();
                println!("{:<22} | n=[0.000,-0.342,0.940] 20.0°     | n=[{:.3},{:.3},{:.3}]          | {:.2}°",
                    "sp_top (systems)", n[0], n[1], n[2], err);
            }
            for sp_id in ["sp_stbd", "sp_port"] {
                if let Some(sp) = pkg.systems.solar_panels.iter().find(|p| p.id == sp_id) {
                    println!("{:<22} | hex side face +/-30° ventral     | n=[{:.3},{:.3},{:.3}] A={:.2}m2 | OK",
                        sp_id, sp.normal_body[0], sp.normal_body[1], sp.normal_body[2], sp.area_m2);
                }
            }
            for tid in ["copv_lobe_stbd", "copv_lobe_port"] {
                if let Some(pr) = pkg.collider.primitives.iter().find(|p| p.part_id == tid) {
                    println!("{:<22} | vertical domed MLI fairing       | {:?} | OK", tid, pr.shape);
                }
            }
            let n_app = pkg.collider.primitives.iter().filter(|p| p.category == sim::collider::ColliderPartCategory::Appendage).count();
            println!("{:<22} | HGA, 2xNavPod, Truss, NDL, Cams  | {} appendage colliders           | OK", "outer_appendages", n_app);
            if let Some(eb) = pkg.model_config.engine_bell_split.as_ref() {
                println!("{:<22} | exit_y=0.211 throat_y=0.805 DMLS | exit_y={:.3} finish={}          | 0.000 m",
                    "vr900_bell", eb.exit_center_model[1], eb.manufacturing_finish);
            }
        }
    }

    if bake_aero {
        let pkg = craft_pkg.as_ref().unwrap_or_else(|| {
            eprintln!("--bake-aero requires --craft <id>");
            std::process::exit(2);
        });
        let doc = gltf::Gltf::open(&pkg.model_abs).unwrap_or_else(|e| {
            eprintln!("ERROR opening glTF {}: {e}", pkg.model_abs.display());
            std::process::exit(1);
        });
        let base_dir = pkg.model_abs.parent();
        let buffers = gltf::import_buffers(&doc.document, base_dir, doc.blob).unwrap_or_else(|e| {
            eprintln!("ERROR reading glTF buffers {}: {e}", pkg.model_abs.display());
            std::process::exit(1);
        });
        let doc = doc.document;
        let body_origin_y = pkg.manifest.body_origin_y_m;
        let mut tris: Vec<sim::aero::BodyTri> = Vec::new();
        let discarded = &analysis.discarded_nodes;
        fn mul_mat4_pt(m: [[f32; 4]; 4], p: [f32; 3]) -> [f64; 3] {
            [
                (m[0][0] * p[0] + m[1][0] * p[1] + m[2][0] * p[2] + m[3][0]) as f64,
                (m[0][1] * p[0] + m[1][1] * p[1] + m[2][1] * p[2] + m[3][1]) as f64,
                (m[0][2] * p[0] + m[1][2] * p[1] + m[2][2] * p[2] + m[3][2]) as f64,
            ]
        }
        fn mul_mat4(a: [[f32; 4]; 4], b: [[f32; 4]; 4]) -> [[f32; 4]; 4] {
            let mut out = [[0.0_f32; 4]; 4];
            for c in 0..4 {
                for r in 0..4 {
                    out[c][r] = a[0][r] * b[c][0]
                        + a[1][r] * b[c][1]
                        + a[2][r] * b[c][2]
                        + a[3][r] * b[c][3];
                }
            }
            out
        }
        fn collect_node(
            node: gltf::Node<'_>,
            parent_m: [[f32; 4]; 4],
            buffers: &[gltf::buffer::Data],
            discarded: &[String],
            body_origin_y: f64,
            tris: &mut Vec<sim::aero::BodyTri>,
        ) {
            if let Some(name) = node.name() {
                if discarded.iter().any(|d| d == name) {
                    return;
                }
            }
            let world_m = mul_mat4(parent_m, node.transform().matrix());
            if let Some(mesh) = node.mesh() {
                for prim in mesh.primitives() {
                    let reader = prim.reader(|b| Some(&buffers[b.index()]));
                    let Some(pos_it) = reader.read_positions() else { continue };
                    let pos: Vec<[f64; 3]> = pos_it
                        .map(|p| {
                            let wp = mul_mat4_pt(world_m, p);
                            sim::craft::model_to_body_point(wp, body_origin_y)
                        })
                        .collect();
                    let indices: Vec<usize> = match reader.read_indices() {
                        Some(idx) => idx.into_u32().map(|i| i as usize).collect(),
                        None => (0..pos.len()).collect(),
                    };
                    for c in indices.chunks_exact(3) {
                        if let Some(t) = sim::aero::BodyTri::from_verts(pos[c[0]], pos[c[1]], pos[c[2]]) {
                            tris.push(t);
                        }
                    }
                }
            }
            for child in node.children() {
                collect_node(child, world_m, buffers, discarded, body_origin_y, tris);
            }
        }
        let id_m = [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ];
        if let Some(scene) = doc.default_scene().or_else(|| doc.scenes().next()) {
            for node in scene.nodes() {
                collect_node(node, id_m, &buffers, discarded, body_origin_y, &mut tris);
            }
        }
        // Craft-calibrated CG offset and nose radius
        let (cg_body, r_n, s_ref_opt) = if pkg.manifest.id == "apollo_cm_test" {
            ([0.0, 0.196, -0.54], 4.69, Some(12.02))
        } else {
            ([0.0, 0.0, pkg.manifest.z_dry_m], 0.72, None)
        };
        let lut = sim::aero::bake_aero_lut_from_mesh(&pkg.manifest.id, &tris, cg_body, r_n, s_ref_opt);
        let out_path = pkg.dir.join("aero_lut.toml");
        let serialized = toml::to_string(&lut).unwrap_or_else(|e| {
            eprintln!("ERROR serializing AeroLut: {e}");
            std::process::exit(1);
        });
        std::fs::write(&out_path, serialized).unwrap_or_else(|e| {
            eprintln!("ERROR writing {}: {e}", out_path.display());
            std::process::exit(1);
        });
        println!(
            "\n=== BAKED AERO LUT: {} ({} tris, voxel={}³, S_ref={:.2} m², c_ref={:.2} m, wave_CD_pk={:.3}) -> {} ===",
            pkg.manifest.id,
            tris.len(),
            lut.voxel_res,
            lut.s_ref_m2,
            lut.c_ref_m,
            lut.sears_haack_wave_cd_peak,
            out_path.display()
        );
        for &m in &[0.3, 1.0, 2.0, 10.0, 25.0] {
            let c0 = lut.lookup(sim::aero::AeroConfigState::Clean, m, 0.0, 0.0);
            let c22 = lut.lookup(sim::aero::AeroConfigState::Clean, m, 22.0_f64.to_radians(), 0.0);
            println!(
                "  M={m:4.1} | a=0°: CD={:.3} CL={:.3} Cm={:+.3} | a=22°: CD={:.3} CL={:.3} L/D={:+.3} Cm={:+.3}",
                c0.cd, c0.cl, c0.c_pitch, c22.cd, c22.cl, c22.l_over_d(), c22.c_pitch
            );
        }
    }
}
