use std::path::PathBuf;

use assets_tooling::{format_diff_table, GltfMeshAnalysis};
use sim::craft::HardpointsFile;

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let mut gltf_path: Option<PathBuf> = None;
    let mut hp_path: Option<PathBuf> = None;
    let mut sys_path: Option<PathBuf> = None;
    let mut dump_components = false;
    let mut validate = false;
    let mut diff_table = false;
    let mut audit_rcs_pv = false;
    let mut min_tris = 4usize;
    let mut limit = 80usize;

    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--gltf" => {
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
                eprintln!("Usage: inspect_craft --gltf <path> [--hardpoints <path>] [--systems <path>] [--dump-components] [--validate] [--diff-table] [--audit-rcs-pv]");
                std::process::exit(2);
            }
        }
        i += 1;
    }

    let gltf_path = gltf_path.unwrap_or_else(|| {
        eprintln!("Missing --gltf <path>");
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

    if let Some(ref hp_path) = hp_path {
        let raw = match std::fs::read_to_string(hp_path) {
            Ok(r) => r,
            Err(e) => {
                eprintln!("ERROR reading {}: {e}", hp_path.display());
                std::process::exit(1);
            }
        };
        let hp: HardpointsFile = match toml::from_str(&raw) {
            Ok(h) => h,
            Err(e) => {
                eprintln!("ERROR parsing {}: {e}", hp_path.display());
                std::process::exit(1);
            }
        };

        if validate {
            let report = analysis.validate_hardpoints(&hp);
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
            if !report.is_ok() {
                std::process::exit(1);
            }
        }

        if diff_table {
            println!("\n{}", format_diff_table(&hp));
        }

        if audit_rcs_pv {
            let sp = sys_path
                .clone()
                .or_else(|| hp_path.parent().map(|d| d.join("systems.toml")))
                .unwrap_or_else(|| PathBuf::from("systems.toml"));
            let sraw = std::fs::read_to_string(&sp).unwrap_or_else(|e| {
                eprintln!("ERROR reading {}: {e}", sp.display());
                std::process::exit(1);
            });
            let sys_file: sim::craft::SystemsFile = toml::from_str(&sraw).unwrap_or_else(|e| {
                eprintln!("ERROR parsing {}: {e}", sp.display());
                std::process::exit(1);
            });
            let rpt = analysis.audit_rcs_impingement_and_pv(&sys_file, &hp, 2.08, [0.0, 0.0, 0.65]);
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
}
