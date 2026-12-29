//! Offline NASA CEA `.out` / Cantera `.json` importer producing `PropellantTableFile` TOML
//! for `sim::systems::combustion_db`.

use std::path::PathBuf;

use sim::systems::combustion_db::{EquilibriumBlock, PropellantTableFile};

fn parse_cantera_json(raw: &str, mixture_id: &str) -> Result<PropellantTableFile, String> {
    let val: serde_json::Value =
        serde_json::from_str(raw).map_err(|e| format!("invalid Cantera JSON: {e}"))?;
    let mut table: PropellantTableFile = if val.get("shifting").is_some() && val.get("frozen").is_some() {
        serde_json::from_value(val).map_err(|e| format!("Cantera schema mismatch: {e}"))?
    } else {
        // Minimal row-list format: { "points": [{ "of", "c_star", "t_c", "gamma", "m_mol", "cf_vac", ... }] }
        let pts = val
            .get("points")
            .and_then(|v| v.as_array())
            .ok_or_else(|| "JSON requires either full PropellantTableFile or 'points' array".to_owned())?;
        let mut of_grid = Vec::with_capacity(pts.len());
        let mut c_star = Vec::with_capacity(pts.len());
        let mut t_c = Vec::with_capacity(pts.len());
        let mut gamma = Vec::with_capacity(pts.len());
        let mut m_mol = Vec::with_capacity(pts.len());
        let mut cf_vac = Vec::with_capacity(pts.len());
        let mut zeros = Vec::with_capacity(pts.len());
        let mut h2o = Vec::with_capacity(pts.len());
        for p in pts {
            of_grid.push(p.get("of").and_then(|v| v.as_f64()).ok_or("point missing 'of'")?);
            c_star.push(p.get("c_star").and_then(|v| v.as_f64()).ok_or("point missing 'c_star'")?);
            t_c.push(p.get("t_c").and_then(|v| v.as_f64()).ok_or("point missing 't_c'")?);
            gamma.push(p.get("gamma").and_then(|v| v.as_f64()).unwrap_or(1.2));
            m_mol.push(p.get("m_mol").and_then(|v| v.as_f64()).unwrap_or(20.0));
            cf_vac.push(p.get("cf_vac").and_then(|v| v.as_f64()).unwrap_or(1.75));
            h2o.push(p.get("h2o").and_then(|v| v.as_f64()).unwrap_or(0.35));
            zeros.push(0.0);
        }
        let blk = EquilibriumBlock {
            c_star_by_of: c_star,
            t_chamber_by_of: t_c,
            gamma_by_of: gamma,
            m_mol_by_of: m_mol,
            cf_vac_by_of: cf_vac,
            pc_cstar_exp: 0.012,
            pc_tc_exp: 0.020,
            eps_cf_slope: 0.085,
            co2_by_of: zeros.clone(),
            co_by_of: zeros.clone(),
            h2o_by_of: h2o,
            h2_by_of: zeros.clone(),
            oh_by_of: zeros.clone(),
            o2_by_of: zeros.clone(),
            n2_by_of: zeros.clone(),
            he_by_of: zeros.clone(),
            soot_by_of: zeros,
        };
        let mut frozen = blk.clone();
        for c in &mut frozen.c_star_by_of {
            *c *= 0.985;
        }
        for f in &mut frozen.cf_vac_by_of {
            *f *= 0.965;
        }
        let nom_of = of_grid[of_grid.len() / 2];
        PropellantTableFile {
            id: val
                .get("id")
                .and_then(|v| v.as_str())
                .unwrap_or(mixture_id)
                .to_owned(),
            display_name: val
                .get("display_name")
                .and_then(|v| v.as_str())
                .unwrap_or(mixture_id)
                .to_owned(),
            is_monoprop: val.get("is_monoprop").and_then(|v| v.as_bool()).unwrap_or(false),
            is_cold_gas: val.get("is_cold_gas").and_then(|v| v.as_bool()).unwrap_or(false),
            nominal_of_ratio: val.get("nominal_of_ratio").and_then(|v| v.as_f64()).unwrap_or(nom_of),
            nominal_pc_bar: val.get("nominal_pc_bar").and_then(|v| v.as_f64()).unwrap_or(45.0),
            nominal_t_inlet_k: val.get("nominal_t_inlet_k").and_then(|v| v.as_f64()).unwrap_or(100.0),
            eta_c_star: val.get("eta_c_star").and_then(|v| v.as_f64()).unwrap_or(0.96),
            c_star_t_inlet_coeff: 0.00025,
            of_grid,
            pc_grid_bar: vec![10.0, 25.0, 45.0, 80.0],
            eps_grid: vec![10.0, 40.0, 80.0, 120.0],
            shifting: blk,
            frozen,
        }
    };
    if table.id.is_empty() {
        table.id = mixture_id.to_owned();
    }
    table.validate()?;
    Ok(table)
}

fn parse_cea_out(raw: &str, mixture_id: &str) -> Result<PropellantTableFile, String> {
    // Parse standard NASA CEA rocket summary markers: O/F=, T, K, M, (1/n), GAMMAs, CSTAR, M/SEC, CF.
    let mut of_grid = Vec::new();
    let mut t_c = Vec::new();
    let mut m_mol = Vec::new();
    let mut gamma = Vec::new();
    let mut c_star = Vec::new();
    let mut cf_vac = Vec::new();
    let mut cur_pc_bar = 45.0_f64;

    let last_num = |line: &str| -> Option<f64> {
        line.split_whitespace().rev().find_map(|tok| tok.parse::<f64>().ok())
    };
    let first_num_after = |line: &str, key: &str| -> Option<f64> {
        let idx = line.find(key)?;
        line[idx + key.len()..]
            .split_whitespace()
            .find_map(|tok| tok.trim_end_matches(',').parse::<f64>().ok())
    };

    for line in raw.lines() {
        let l = line.trim();
        if let Some(v) = first_num_after(l, "O/F=") {
            of_grid.push(v);
        } else if l.starts_with("P, BAR") {
            if let Some(v) = l.split_whitespace().nth(2).and_then(|s| s.parse::<f64>().ok()) {
                cur_pc_bar = v;
            }
        } else if l.starts_with("T, K") {
            if let Some(v) = l.split_whitespace().nth(2).and_then(|s| s.parse::<f64>().ok()) {
                t_c.push(v);
            }
        } else if l.starts_with("M, (1/n)") {
            if let Some(v) = l.split_whitespace().nth(2).and_then(|s| s.parse::<f64>().ok()) {
                m_mol.push(v);
            }
        } else if l.starts_with("GAMMAs") {
            if let Some(v) = l.split_whitespace().nth(1).and_then(|s| s.parse::<f64>().ok()) {
                gamma.push(v);
            }
        } else if l.starts_with("CSTAR, M/SEC") {
            if let Some(v) = last_num(l) {
                c_star.push(v);
            }
        } else if l.starts_with("CF") && !l.starts_with("CF/") {
            if let Some(v) = last_num(l) {
                cf_vac.push(v);
            }
        }
    }

    let n = of_grid.len().min(c_star.len()).min(t_c.len());
    if n < 2 {
        return Err(format!("CEA output yielded only {n} complete O/F stations (need >= 2)"));
    }
    of_grid.truncate(n);
    c_star.truncate(n);
    t_c.truncate(n);
    m_mol.resize(n, 20.0);
    gamma.resize(n, 1.20);
    cf_vac.resize(n, 1.78);

    // Sort stations ascending by O/F.
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&a, &b| of_grid[a].total_cmp(&of_grid[b]));
    let pick = |src: &[f64]| order.iter().map(|&i| src[i]).collect::<Vec<_>>();
    let of_s = pick(&of_grid);
    let zeros = vec![0.0; n];
    let shifting = EquilibriumBlock {
        c_star_by_of: pick(&c_star),
        t_chamber_by_of: pick(&t_c),
        gamma_by_of: pick(&gamma),
        m_mol_by_of: pick(&m_mol),
        cf_vac_by_of: pick(&cf_vac),
        pc_cstar_exp: 0.012,
        pc_tc_exp: 0.020,
        eps_cf_slope: 0.085,
        co2_by_of: zeros.clone(),
        co_by_of: zeros.clone(),
        h2o_by_of: vec![0.35; n],
        h2_by_of: zeros.clone(),
        oh_by_of: zeros.clone(),
        o2_by_of: zeros.clone(),
        n2_by_of: zeros.clone(),
        he_by_of: zeros.clone(),
        soot_by_of: zeros,
    };
    let mut frozen = shifting.clone();
    for c in &mut frozen.c_star_by_of {
        *c *= 0.985;
    }
    for f in &mut frozen.cf_vac_by_of {
        *f *= 0.965;
    }
    let table = PropellantTableFile {
        id: mixture_id.to_owned(),
        display_name: mixture_id.to_uppercase(),
        is_monoprop: false,
        is_cold_gas: false,
        nominal_of_ratio: of_s[n / 2],
        nominal_pc_bar: cur_pc_bar,
        nominal_t_inlet_k: 100.0,
        eta_c_star: 0.96,
        c_star_t_inlet_coeff: 0.00025,
        of_grid: of_s,
        pc_grid_bar: vec![10.0, 25.0, cur_pc_bar.max(30.0), 80.0],
        eps_grid: vec![10.0, 40.0, 80.0, 120.0],
        shifting,
        frozen,
    };
    table.validate()?;
    Ok(table)
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let mut input: Option<PathBuf> = None;
    let mut output: Option<PathBuf> = None;
    let mut mixture_id = String::from("custom_prop");

    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--input" => {
                i += 1;
                input = args.get(i).map(PathBuf::from);
            }
            "--output" => {
                i += 1;
                output = args.get(i).map(PathBuf::from);
            }
            "--mixture-id" => {
                i += 1;
                if let Some(s) = args.get(i) {
                    mixture_id = s.clone();
                }
            }
            other => {
                eprintln!("Unknown arg: {other}");
                eprintln!("Usage: import_cea --input <cea.out|cantera.json> --output <table.toml> [--mixture-id <id>]");
                std::process::exit(2);
            }
        }
        i += 1;
    }

    let (Some(input), Some(output)) = (input, output) else {
        eprintln!("Usage: import_cea --input <cea.out|cantera.json> --output <table.toml> [--mixture-id <id>]");
        std::process::exit(2);
    };
    let raw = std::fs::read_to_string(&input).unwrap_or_else(|e| {
        eprintln!("ERROR reading {}: {e}", input.display());
        std::process::exit(1);
    });
    let table = if input.extension().and_then(|s| s.to_str()) == Some("json") {
        parse_cantera_json(&raw, &mixture_id)
    } else {
        parse_cea_out(&raw, &mixture_id)
    }
    .unwrap_or_else(|e| {
        eprintln!("ERROR parsing {}: {e}", input.display());
        std::process::exit(1);
    });
    let out_toml = toml::to_string_pretty(&table).unwrap_or_else(|e| {
        eprintln!("ERROR serializing TOML: {e}");
        std::process::exit(1);
    });
    if let Some(parent) = output.parent() {
        let _ = std::fs::create_dir_all(parent);
    }
    std::fs::write(&output, out_toml).unwrap_or_else(|e| {
        eprintln!("ERROR writing {}: {e}", output.display());
        std::process::exit(1);
    });
    println!(
        "Wrote {} ({} O/F stations, id='{}')",
        output.display(),
        table.of_grid.len(),
        table.id
    );
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim::systems::combustion_db::{CombustionDatabase, CombustionQuery, EquilibriumMode};

    #[test]
    fn cea_and_cantera_roundtrip_into_combustion_db() {
        let cea_sample = r#"
O/F= 2.8000
P, BAR   45.00
T, K     3180.0
M, (1/n) 18.20
GAMMAs   1.19
CSTAR, M/SEC   1815.0
CF             1.82
O/F= 3.5000
P, BAR   45.00
T, K     3510.0
M, (1/n) 20.10
GAMMAs   1.16
CSTAR, M/SEC   1845.0
CF             1.86
"#;
        let t = parse_cea_out(cea_sample, "test_methalox").expect("parse cea");
        let serialized = toml::to_string_pretty(&t).expect("serialize");
        let roundtrip: PropellantTableFile = toml::from_str(&serialized).expect("deserialize");
        let mut db = CombustionDatabase::load_default();
        db.insert_table(roundtrip);
        let ev = db.query(&CombustionQuery {
            mixture_id: "test_methalox",
            mode: EquilibriumMode::Shifting,
            of_ratio: 3.5,
            pc_bar: 45.0,
            t_inlet_k: 100.0,
            eps_area: 80.0,
            p_amb_bar: 0.0,
        });
        assert!((ev.t_chamber_k - 3510.0).abs() < 2.0, "got Tc={}", ev.t_chamber_k);
        assert!(ev.isp_s > 300.0 && ev.isp_s < 380.0, "got Isp={}", ev.isp_s);

        let json_sample = r#"{
            "id": "test_json_prop",
            "points": [
                {"of": 2.5, "c_star": 1790.0, "t_c": 3000.0, "gamma": 1.20, "m_mol": 17.8, "cf_vac": 1.80},
                {"of": 3.5, "c_star": 1845.0, "t_c": 3510.0, "gamma": 1.16, "m_mol": 20.1, "cf_vac": 1.86}
            ]
        }"#;
        let tj = parse_cantera_json(json_sample, "fallback").expect("parse cantera json");
        assert_eq!(tj.id, "test_json_prop");
        assert_eq!(tj.of_grid.len(), 2);
    }
}
