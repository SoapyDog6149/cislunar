//! Headless multi-threaded Monte Carlo landing-ellipse dispersal CLI (`mc_dispersal`).
//! Usage:
//!   cargo run --release -p ui --bin mc_dispersal -- -n 1000 --seed 20261001 --craft nova_c_im3 --site "Reiner Gamma" --out-dir /tmp/mc_out

use sim::monte_carlo::{records_to_csv, run_monte_carlo, MonteCarloConfig};
use std::path::PathBuf;

fn main() {
    let mut cfg = MonteCarloConfig::default();
    let mut out_dir = PathBuf::from("mc_out");
    let args: Vec<String> = std::env::args().collect();
    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "-n" | "--runs" if i + 1 < args.len() => {
                cfg.num_runs = args[i + 1].parse().unwrap_or(1000);
                i += 2;
            }
            "--seed" if i + 1 < args.len() => {
                cfg.seed = args[i + 1].parse().unwrap_or(cfg.seed);
                i += 2;
            }
            "--craft" if i + 1 < args.len() => {
                cfg.craft_id = args[i + 1].clone();
                i += 2;
            }
            "--site" if i + 1 < args.len() => {
                cfg.site_name = args[i + 1].clone();
                i += 2;
            }
            "--out-dir" if i + 1 < args.len() => {
                out_dir = PathBuf::from(&args[i + 1]);
                i += 2;
            }
            _ => i += 1,
        }
    }

    let t0 = std::time::Instant::now();
    let (records, summary) = run_monte_carlo(&cfg);
    let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;

    std::fs::create_dir_all(&out_dir).expect("create out-dir");
    let csv_path = out_dir.join("mc_runs.csv");
    let json_path = out_dir.join("mc_summary.json");
    std::fs::write(&csv_path, records_to_csv(&records)).expect("write mc_runs.csv");
    let json = serde_json::to_string_pretty(&summary).expect("serialize mc_summary.json");
    std::fs::write(&json_path, json).expect("write mc_summary.json");

    println!(
        "[mc_dispersal] {} runs (seed={}) in {:.1} ms | 3-sigma ellipse: {:.1}m x {:.1}m az={:.1}deg | success={:.1}% tilt={:.1}% crash={:.1}%",
        summary.num_runs,
        summary.seed,
        elapsed_ms,
        summary.semi_major_m,
        summary.semi_minor_m,
        summary.azimuth_deg,
        summary.touchdown_success_pct,
        summary.max_tilt_pct,
        summary.crash_pct,
    );
    println!("  CSV : {}", csv_path.display());
    println!("  JSON: {}", json_path.display());
}
