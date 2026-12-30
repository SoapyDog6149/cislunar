//! Precomputed NASA CEA-derived multidimensional combustion thermochemistry database.
//!
//! Zero equilibrium solves run inside the 200 Hz simulation loop: tables under
//! `data/propellants/*.toml` are loaded once (with compiled-in fallbacks) and queried via fast
//! multilinear interpolation over `(O/F, P_c, T_inlet, ε, P_ambient)`.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::OnceLock;

use serde::{Deserialize, Serialize};

use crate::constants::G0_M_S2;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EquilibriumMode {
    #[default]
    Shifting,
    Frozen,
}

impl EquilibriumMode {
    pub const fn label(self) -> &'static str {
        match self {
            EquilibriumMode::Shifting => "Shifting Eq",
            EquilibriumMode::Frozen => "Frozen Eq",
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ExhaustSpecies {
    pub co2: f64,
    pub co: f64,
    pub h2o: f64,
    pub h2: f64,
    pub oh: f64,
    pub o2: f64,
    pub n2: f64,
    pub he: f64,
    pub soot: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct EquilibriumBlock {
    pub c_star_by_of: Vec<f64>,
    pub t_chamber_by_of: Vec<f64>,
    pub gamma_by_of: Vec<f64>,
    pub m_mol_by_of: Vec<f64>,
    pub cf_vac_by_of: Vec<f64>,
    #[serde(default = "default_pc_cstar_exp")]
    pub pc_cstar_exp: f64,
    #[serde(default = "default_pc_tc_exp")]
    pub pc_tc_exp: f64,
    #[serde(default = "default_eps_cf_slope")]
    pub eps_cf_slope: f64,
    pub co2_by_of: Vec<f64>,
    pub co_by_of: Vec<f64>,
    pub h2o_by_of: Vec<f64>,
    pub h2_by_of: Vec<f64>,
    pub oh_by_of: Vec<f64>,
    pub o2_by_of: Vec<f64>,
    pub n2_by_of: Vec<f64>,
    pub he_by_of: Vec<f64>,
    pub soot_by_of: Vec<f64>,
}

fn default_pc_cstar_exp() -> f64 {
    0.012
}
fn default_pc_tc_exp() -> f64 {
    0.020
}
fn default_eps_cf_slope() -> f64 {
    0.085
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PropellantTableFile {
    pub id: String,
    pub display_name: String,
    #[serde(default)]
    pub is_monoprop: bool,
    #[serde(default)]
    pub is_cold_gas: bool,
    pub nominal_of_ratio: f64,
    pub nominal_pc_bar: f64,
    pub nominal_t_inlet_k: f64,
    pub eta_c_star: f64,
    #[serde(default = "default_t_inlet_coeff")]
    pub c_star_t_inlet_coeff: f64,
    pub of_grid: Vec<f64>,
    pub pc_grid_bar: Vec<f64>,
    pub eps_grid: Vec<f64>,
    pub shifting: EquilibriumBlock,
    pub frozen: EquilibriumBlock,
}

fn default_t_inlet_coeff() -> f64 {
    0.00025
}

impl PropellantTableFile {
    pub fn validate(&self) -> Result<(), String> {
        let n = self.of_grid.len();
        if n < 2 {
            return Err(format!("table '{}' requires at least 2 O/F grid points", self.id));
        }
        for w in self.of_grid.windows(2) {
            if w[1] <= w[0] {
                return Err(format!("table '{}' of_grid must be strictly increasing", self.id));
            }
        }
        for (mode_name, blk) in [("shifting", &self.shifting), ("frozen", &self.frozen)] {
            for (field, len) in [
                ("c_star_by_of", blk.c_star_by_of.len()),
                ("t_chamber_by_of", blk.t_chamber_by_of.len()),
                ("gamma_by_of", blk.gamma_by_of.len()),
                ("m_mol_by_of", blk.m_mol_by_of.len()),
                ("cf_vac_by_of", blk.cf_vac_by_of.len()),
                ("co2_by_of", blk.co2_by_of.len()),
                ("co_by_of", blk.co_by_of.len()),
                ("h2o_by_of", blk.h2o_by_of.len()),
                ("h2_by_of", blk.h2_by_of.len()),
                ("oh_by_of", blk.oh_by_of.len()),
                ("o2_by_of", blk.o2_by_of.len()),
                ("n2_by_of", blk.n2_by_of.len()),
                ("he_by_of", blk.he_by_of.len()),
                ("soot_by_of", blk.soot_by_of.len()),
            ] {
                if len != n {
                    return Err(format!(
                        "table '{}' {mode_name}.{field} len {len} != of_grid len {n}",
                        self.id
                    ));
                }
            }
        }
        Ok(())
    }
}

#[derive(Clone, Debug)]
pub struct CombustionQuery<'a> {
    pub mixture_id: &'a str,
    pub of_ratio: f64,
    pub pc_bar: f64,
    pub t_inlet_k: f64,
    pub eps_area: f64,
    pub p_amb_bar: f64,
    pub mode: EquilibriumMode,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct CombustionEval {
    pub c_star_m_s: f64,
    pub t_chamber_k: f64,
    pub gamma: f64,
    pub m_mol_g_mol: f64,
    pub cf: f64,
    pub isp_s: f64,
    pub eta_c_star: f64,
    pub exhaust: ExhaustSpecies,
    pub plume_rgb_tint: [f32; 3],
    pub wall_heat_scale: f64,
}

impl Default for CombustionEval {
    fn default() -> Self {
        Self {
            c_star_m_s: 1845.0,
            t_chamber_k: 3510.0,
            gamma: 1.155,
            m_mol_g_mol: 20.6,
            cf: 1.849,
            isp_s: 335.0,
            eta_c_star: 0.963,
            exhaust: ExhaustSpecies {
                co2: 0.125,
                co: 0.130,
                h2o: 0.435,
                h2: 0.135,
                oh: 0.072,
                o2: 0.036,
                n2: 0.0,
                he: 0.0,
                soot: 0.0,
            },
            plume_rgb_tint: [0.76, 0.84, 1.0],
            wall_heat_scale: 1.0,
        }
    }
}

fn interp_1d(xs: &[f64], ys: &[f64], x: f64) -> f64 {
    if xs.is_empty() || ys.is_empty() {
        return 0.0;
    }
    if x <= xs[0] {
        return ys[0];
    }
    let last = xs.len() - 1;
    if x >= xs[last] {
        return ys[last];
    }
    let mut idx = 0usize;
    for i in 0..last {
        if x >= xs[i] && x <= xs[i + 1] {
            idx = i;
            break;
        }
    }
    let t = (x - xs[idx]) / (xs[idx + 1] - xs[idx]).max(1e-12);
    ys[idx] + (ys[idx + 1] - ys[idx]) * t
}

pub struct CombustionDatabase {
    tables: BTreeMap<String, PropellantTableFile>,
}

const EMBED_LOX_LCH4: &str = include_str!("../../../../data/propellants/lox_lch4.toml");
const EMBED_LOX_LH2: &str = include_str!("../../../../data/propellants/lox_lh2.toml");
const EMBED_MMH_NTO: &str = include_str!("../../../../data/propellants/mmh_nto.toml");
const EMBED_N2H4: &str = include_str!("../../../../data/propellants/n2h4.toml");
const EMBED_GHE: &str = include_str!("../../../../data/propellants/ghe_cold_gas.toml");
const EMBED_GN2: &str = include_str!("../../../../data/propellants/gn2_cold_gas.toml");

fn probe_propellants_dir() -> Option<PathBuf> {
    let rel = Path::new("data/propellants");
    for base in [PathBuf::from("."), PathBuf::from(".."), PathBuf::from("../..")] {
        let p = base.join(rel);
        if p.is_dir() {
            return Some(p);
        }
    }
    if let Ok(exe) = std::env::current_exe() {
        let mut cur = exe.parent();
        for _ in 0..6 {
            if let Some(d) = cur {
                let p = d.join(rel);
                if p.is_dir() {
                    return Some(p);
                }
                cur = d.parent();
            } else {
                break;
            }
        }
    }
    None
}

impl CombustionDatabase {
    pub fn global() -> &'static CombustionDatabase {
        static DB: OnceLock<CombustionDatabase> = OnceLock::new();
        DB.get_or_init(CombustionDatabase::load_default)
    }

    pub fn load_default() -> Self {
        let mut tables = BTreeMap::new();
        // Always seed compiled-in defaults first so tests/standalone binaries work anywhere.
        for raw in [
            EMBED_LOX_LCH4,
            EMBED_LOX_LH2,
            EMBED_MMH_NTO,
            EMBED_N2H4,
            EMBED_GHE,
            EMBED_GN2,
        ] {
            if let Ok(tbl) = toml::from_str::<PropellantTableFile>(raw) {
                if tbl.validate().is_ok() {
                    tables.insert(tbl.id.clone(), tbl);
                }
            }
        }
        // Overlay disk files from data/propellants/*.toml if present.
        if let Some(dir) = probe_propellants_dir() {
            if let Ok(entries) = std::fs::read_dir(dir) {
                for ent in entries.flatten() {
                    let path = ent.path();
                    if path.extension().and_then(|e| e.to_str()) == Some("toml") {
                        if let Ok(raw) = std::fs::read_to_string(&path) {
                            if let Ok(tbl) = toml::from_str::<PropellantTableFile>(&raw) {
                                if tbl.validate().is_ok() {
                                    tables.insert(tbl.id.clone(), tbl);
                                }
                            }
                        }
                    }
                }
            }
        }
        Self { tables }
    }

    pub fn insert_table(&mut self, tbl: PropellantTableFile) {
        self.tables.insert(tbl.id.clone(), tbl);
    }

    pub fn table(&self, mixture_id: &str) -> Option<&PropellantTableFile> {
        self.tables.get(mixture_id)
    }

    pub fn mixture_ids(&self) -> Vec<&str> {
        self.tables.keys().map(|s| s.as_str()).collect()
    }

    pub fn query(&self, q: &CombustionQuery<'_>) -> CombustionEval {
        let tbl = match self.tables.get(q.mixture_id).or_else(|| self.tables.get("lox_lch4")) {
            Some(t) => t,
            None => return CombustionEval::default(),
        };
        let blk = match q.mode {
            EquilibriumMode::Shifting => &tbl.shifting,
            EquilibriumMode::Frozen => &tbl.frozen,
        };
        let of_clamped = if tbl.is_monoprop || tbl.is_cold_gas {
            tbl.nominal_of_ratio
        } else {
            q.of_ratio.clamp(tbl.of_grid[0], *tbl.of_grid.last().unwrap_or(&tbl.nominal_of_ratio))
        };
        let pc_min = tbl.pc_grid_bar.first().copied().unwrap_or(1.0).max(0.1);
        let pc_max = tbl.pc_grid_bar.last().copied().unwrap_or(100.0).max(pc_min);
        let pc = q.pc_bar.clamp(pc_min, pc_max);
        let pc_ratio = (pc / tbl.nominal_pc_bar.max(0.1)).clamp(0.05, 10.0);

        let eps_min = tbl.eps_grid.first().copied().unwrap_or(10.0).max(1.0);
        let eps_max = tbl.eps_grid.last().copied().unwrap_or(120.0).max(eps_min);
        let eps = q.eps_area.clamp(eps_min, eps_max);
        let eps_ref = if tbl.id == "lox_lch4" {
            80.0
        } else if tbl.id == "lox_lh2" || tbl.id == "mmh_nto" {
            60.0
        } else {
            50.0
        };

        let c_star_base = interp_1d(&tbl.of_grid, &blk.c_star_by_of, of_clamped);
        let t_c_base = interp_1d(&tbl.of_grid, &blk.t_chamber_by_of, of_clamped);
        let gamma = interp_1d(&tbl.of_grid, &blk.gamma_by_of, of_clamped).clamp(1.05, 1.75);
        let m_mol = interp_1d(&tbl.of_grid, &blk.m_mol_by_of, of_clamped).clamp(2.0, 50.0);
        let cf_vac_base = interp_1d(&tbl.of_grid, &blk.cf_vac_by_of, of_clamped);

        let t_in_ratio = (q.t_inlet_k.max(20.0) / tbl.nominal_t_inlet_k.max(20.0)).clamp(0.3, 2.0);
        let c_star_t_factor = if tbl.is_cold_gas {
            t_in_ratio.sqrt()
        } else {
            (1.0 + tbl.c_star_t_inlet_coeff * (q.t_inlet_k - tbl.nominal_t_inlet_k))
                .clamp(0.90, 1.10)
        };
        let c_star_m_s = (c_star_base * pc_ratio.powf(blk.pc_cstar_exp) * c_star_t_factor).max(50.0);
        let t_chamber_k = if tbl.is_cold_gas {
            q.t_inlet_k.max(20.0)
        } else {
            (t_c_base * pc_ratio.powf(blk.pc_tc_exp) * (1.0 + 0.00018 * (q.t_inlet_k - tbl.nominal_t_inlet_k)))
                .clamp(200.0, 4500.0)
        };

        let eps_cf_adj = blk.eps_cf_slope * (eps / eps_ref).ln();
        let cf_vac = (cf_vac_base + eps_cf_adj).max(0.5);
        let p_amb_loss = (q.p_amb_bar.max(0.0) / pc.max(0.1)) * eps;
        let cf = (cf_vac - p_amb_loss).max(0.1);

        // Phase 8: Off-design combustion efficiency η_c* roll-off when O/F or Pc wander far from
        // nominal injector design point (zero penalty right at nominal anchor points).
        let eta_c_star = if tbl.is_cold_gas {
            tbl.eta_c_star
        } else {
            let of_dev = if tbl.is_monoprop {
                0.0
            } else {
                ((of_clamped - tbl.nominal_of_ratio) / tbl.nominal_of_ratio.max(0.2)).abs()
            };
            // Mixing/atomization loss grows quadratically beyond ±8% O/F excursion.
            let of_pen = ((of_dev - 0.08).max(0.0)).powi(2) * 0.28;
            // Low-Pc injector ΔP / residence-time atomization roll-off below ~70% nominal Pc.
            let pc_low = (0.70 - pc_ratio).max(0.0);
            let pc_pen = pc_low * pc_low * 0.14;
            (tbl.eta_c_star * (1.0 - of_pen - pc_pen)).clamp(0.76, tbl.eta_c_star)
        };
        let isp_s = (c_star_m_s * eta_c_star * cf / G0_M_S2).max(1.0);

        let exhaust = ExhaustSpecies {
            co2: interp_1d(&tbl.of_grid, &blk.co2_by_of, of_clamped).clamp(0.0, 1.0),
            co: interp_1d(&tbl.of_grid, &blk.co_by_of, of_clamped).clamp(0.0, 1.0),
            h2o: interp_1d(&tbl.of_grid, &blk.h2o_by_of, of_clamped).clamp(0.0, 1.0),
            h2: interp_1d(&tbl.of_grid, &blk.h2_by_of, of_clamped).clamp(0.0, 1.0),
            oh: interp_1d(&tbl.of_grid, &blk.oh_by_of, of_clamped).clamp(0.0, 1.0),
            o2: interp_1d(&tbl.of_grid, &blk.o2_by_of, of_clamped).clamp(0.0, 1.0),
            n2: interp_1d(&tbl.of_grid, &blk.n2_by_of, of_clamped).clamp(0.0, 1.0),
            he: interp_1d(&tbl.of_grid, &blk.he_by_of, of_clamped).clamp(0.0, 1.0),
            soot: interp_1d(&tbl.of_grid, &blk.soot_by_of, of_clamped).clamp(0.0, 1.0),
        };

        // Plume spectral tint driven by exhaust chemistry (fuel-rich soot -> amber/orange, stoichiometric -> blue-white, ox-rich -> pale cyan/magenta OH).
        let plume_rgb_tint = if tbl.is_cold_gas {
            [0.85, 0.90, 0.96]
        } else if exhaust.soot > 0.005 {
            let s = (exhaust.soot * 18.0).clamp(0.0, 1.0) as f32;
            [
                0.76 + 0.24 * s,
                0.84 - 0.34 * s,
                1.00 - 0.72 * s,
            ]
        } else if exhaust.o2 > 0.08 {
            let ox = ((exhaust.o2 - 0.08) * 3.0).clamp(0.0, 1.0) as f32;
            [0.78 + 0.16 * ox, 0.84 - 0.08 * ox, 1.0]
        } else if exhaust.h2o > 0.60 && exhaust.co2 < 0.01 {
            // Hydrolox pale clear-blue steam glow
            [0.72, 0.86, 1.0]
        } else {
            [0.76, 0.84, 1.0]
        };

        // Chamber radiative wall heat multiplier scales strongly with T_c and oxidizer-rich free O2.
        let t_norm = (t_chamber_k / 3510.0).clamp(0.1, 1.6);
        let ox_boost = 1.0 + (exhaust.o2 - 0.04).max(0.0) * 1.15;
        let wall_heat_scale = if tbl.is_cold_gas {
            0.05
        } else {
            (t_norm.powf(2.2) * ox_boost * pc_ratio.powf(0.35)).clamp(0.15, 2.2)
        };

        CombustionEval {
            c_star_m_s,
            t_chamber_k,
            gamma,
            m_mol_g_mol: m_mol,
            cf,
            isp_s,
            eta_c_star,
            exhaust,
            plume_rgb_tint,
            wall_heat_scale,
        }
    }
}
