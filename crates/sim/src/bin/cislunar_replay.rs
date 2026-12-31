//! Headless `.cslrep` replay verifier CLI (`cislunar-replay`).
//!
//! Usage:
//!   cislunar-replay --verify <path.cslrep> [--craft-dir crafts/nova_c_im3] [--json]
//!   cislunar-replay --generate-sample <out.cslrep> [--craft-dir crafts/nova_c_im3]

use std::path::PathBuf;
use std::process::ExitCode;

use sim::replay::{
    compute_craft_fsw_hash, record_sample_incident_replay, verify_replay, ReplayFile,
};

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut verify_path: Option<PathBuf> = None;
    let mut gen_path: Option<PathBuf> = None;
    let mut craft_dir: Option<PathBuf> = None;
    let mut json_out = false;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--verify" => {
                i += 1;
                if i < args.len() {
                    verify_path = Some(PathBuf::from(&args[i]));
                }
            }
            "--generate-sample" => {
                i += 1;
                if i < args.len() {
                    gen_path = Some(PathBuf::from(&args[i]));
                }
            }
            "--craft-dir" => {
                i += 1;
                if i < args.len() {
                    craft_dir = Some(PathBuf::from(&args[i]));
                }
            }
            "--json" => json_out = true,
            "-h" | "--help" => {
                println!(
                    "cislunar-replay — Deterministic .cslrep flight replay verifier\n\
                     Usage:\n\
                       cislunar-replay --verify <file.cslrep> [--craft-dir <dir>] [--json]\n\
                       cislunar-replay --generate-sample <out.cslrep> [--craft-dir <dir>]"
                );
                return ExitCode::SUCCESS;
            }
            other => {
                if verify_path.is_none() && !other.starts_with('-') {
                    verify_path = Some(PathBuf::from(other));
                }
            }
        }
        i += 1;
    }

    if let Some(out) = gen_path {
        let hash = craft_dir
            .as_deref()
            .and_then(|d| compute_craft_fsw_hash(d).ok())
            .unwrap_or_else(|| "sample_craft_hash".to_owned());
        let rf = record_sample_incident_replay("nova_c_im3", &hash);
        match rf.save_to_path(&out) {
            Ok(()) => {
                println!(
                    "Generated sample .cslrep: {} (steps={}, duration={:.2}s, checkpoints={}, final_hash={})",
                    out.display(),
                    rf.total_steps,
                    rf.duration_s,
                    rf.checkpoints.len(),
                    rf.final_state_hash
                );
                return ExitCode::SUCCESS;
            }
            Err(e) => {
                eprintln!("ERROR: {e}");
                return ExitCode::FAILURE;
            }
        }
    }

    let Some(path) = verify_path else {
        eprintln!("Usage: cislunar-replay --verify <file.cslrep> [--craft-dir <dir>] [--json]");
        return ExitCode::FAILURE;
    };

    let replay = match ReplayFile::load_from_path(&path) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("ERROR: failed to load {}: {e}", path.display());
            return ExitCode::FAILURE;
        }
    };

    let local_hash = craft_dir
        .as_deref()
        .and_then(|d| compute_craft_fsw_hash(d).ok());

    let report = verify_replay(&replay, local_hash.as_deref());
    if json_out {
        println!(
            "{}",
            serde_json::to_string_pretty(&report).unwrap_or_else(|_| "{}".to_owned())
        );
    } else {
        if let Some(ref warn) = report.craft_hash_warning {
            eprintln!("{warn}");
        }
        println!(
            "REPLAY VERIFY [{}]: craft={} steps={} duration={:.2}s checkpoints={}/{} final_hash={} ({})",
            if report.passed { "PASS" } else { "FAIL" },
            replay.header.craft_id,
            replay.total_steps,
            replay.duration_s,
            report.checkpoints_matched,
            report.checkpoints_checked,
            report.actual_final_hash,
            if report.final_hash_matched { "EXACT MATCH" } else { "DRIFT" }
        );
        if let Some(ref mm) = report.first_mismatch {
            eprintln!("MISMATCH: {mm}");
        }
    }

    if report.passed {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}
