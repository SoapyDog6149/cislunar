//! 12-node coupled lumped Thermal Control System (TCS) plus per-face attitude-coupled
//! MLI/radiator surfaces using semi-implicit stabilized integration so stiff T^4 radiation
//! and conduction modes remain unconditionally stable from 200 Hz descent physics through
//! 1000x orbital warp and 28-day lunar day/night soaks.

use serde::{Deserialize, Serialize};

use crate::constants::MOON_RADIUS_M;
use crate::systems::RealismPreset;

const SIGMA_SB: f64 = 5.670_374_419e-8;
const T_SPACE_K: f64 = 2.7;
const SOLAR_FLUX_W_M2: f64 = 1_361.0;
const LUNAR_ALBEDO: f64 = 0.12;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum ThermalNodeId {
    OuterHullMli = 0,
    SolarArrays = 1,
    AvionicsBay = 2,
    BatteryPack = 3,
    LoxTank = 4,
    Lch4Tank = 5,
    CopvHe = 6,
    Vr900Chamber = 7,
    RcsQuad0 = 8,
    RcsQuad1 = 9,
    RcsQuad2 = 10,
    RcsQuad3 = 11,
}

impl ThermalNodeId {
    pub const COUNT: usize = 12;

    pub const ALL: [ThermalNodeId; 12] = [
        ThermalNodeId::OuterHullMli,
        ThermalNodeId::SolarArrays,
        ThermalNodeId::AvionicsBay,
        ThermalNodeId::BatteryPack,
        ThermalNodeId::LoxTank,
        ThermalNodeId::Lch4Tank,
        ThermalNodeId::CopvHe,
        ThermalNodeId::Vr900Chamber,
        ThermalNodeId::RcsQuad0,
        ThermalNodeId::RcsQuad1,
        ThermalNodeId::RcsQuad2,
        ThermalNodeId::RcsQuad3,
    ];

    pub const fn short_label(self) -> &'static str {
        match self {
            ThermalNodeId::OuterHullMli => "Hull MLI",
            ThermalNodeId::SolarArrays => "Solar Arr",
            ThermalNodeId::AvionicsBay => "Avionics",
            ThermalNodeId::BatteryPack => "Battery",
            ThermalNodeId::LoxTank => "LOX Tank",
            ThermalNodeId::Lch4Tank => "LCH4 Tank",
            ThermalNodeId::CopvHe => "COPV He",
            ThermalNodeId::Vr900Chamber => "VR900",
            ThermalNodeId::RcsQuad0 => "RCS Q0",
            ThermalNodeId::RcsQuad1 => "RCS Q1",
            ThermalNodeId::RcsQuad2 => "RCS Q2",
            ThermalNodeId::RcsQuad3 => "RCS Q3",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ThermalNode {
    pub id: ThermalNodeId,
    pub temp_k: f64,
    pub heat_cap_j_k: f64,
    pub min_op_k: f64,
    pub max_op_k: f64,
    pub net_q_w: f64,
    pub heater_w: f64,
    pub heater_on: bool,
    pub heater_set_on_k: f64,
    pub heater_set_off_k: f64,
    pub heater_max_w: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ThermalFaceState {
    pub id: String,
    pub hardpoint_id: String,
    pub surface_kind: String,
    pub area_m2: f64,
    pub alpha_solar: f64,
    pub eps_ir: f64,
    pub heat_cap_j_k: f64,
    pub normal_body: [f64; 3],
    pub bus_conductance_w_k: f64,
    pub temp_k: f64,
    pub q_solar_w: f64,
    pub q_lunar_ir_w: f64,
    pub q_lunar_albedo_w: f64,
    pub q_earthshine_w: f64,
    pub q_rad_w: f64,
    pub net_q_w: f64,
    #[serde(default = "default_louver_open")]
    pub louver_open_frac: f64,
    #[serde(default)]
    pub louver_stuck: bool,
}

fn default_louver_open() -> f64 {
    0.50
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ThermalState {
    pub nodes: Vec<ThermalNode>,
    pub radiator_damage_frac: f64,
    pub radiator_louver_open: f64,
    pub q_in_lox_w: f64,
    pub q_in_lch4_w: f64,
    pub total_heater_w: f64,
    pub lunar_surface_temp_k: f64,
    pub lunar_view_factor: f64,
    pub thermal_cycles_count: u32,
    prev_hull_hot: bool,
    #[serde(default)]
    pub faces: Vec<ThermalFaceState>,
    #[serde(default)]
    pub dust_coating_frac: f64,
    #[serde(default)]
    pub footpad_cond_q_w: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct ThermalStepInput {
    pub pos_mci: [f64; 3],
    pub sun_dir_mci: [f64; 3],
    pub eclipse_vis: f64,
    pub avionics_waste_w: f64,
    pub battery_joule_w: f64,
    pub main_throttle: f64,
    pub rcs_active_quads: [bool; 4],
    pub heaters_powered: bool,
    pub lox_temp_k: f64,
    pub lch4_temp_k: f64,
    pub cryocooler_w: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct ThermalAttitudeExt {
    pub quat_body_to_mci: [f64; 4],
    pub earth_dir_mci: [f64; 3],
    pub dust_coating_frac: f64,
    pub landed_contacts: usize,
}

impl Default for ThermalAttitudeExt {
    fn default() -> Self {
        Self {
            quat_body_to_mci: [1.0, 0.0, 0.0, 0.0],
            earth_dir_mci: [1.0, 0.0, 0.0],
            dust_coating_frac: 0.0,
            landed_contacts: 0,
        }
    }
}

impl Default for ThermalState {
    fn default() -> Self {
        Self::nova_c_nominal()
    }
}

impl ThermalState {
    pub fn nova_c_nominal() -> Self {
        let mk = |id, temp_k, c, min_k, max_k, set_on, set_off, h_max| ThermalNode {
            id,
            temp_k,
            heat_cap_j_k: c,
            min_op_k: min_k,
            max_op_k: max_k,
            net_q_w: 0.0,
            heater_w: 0.0,
            heater_on: false,
            heater_set_on_k: set_on,
            heater_set_off_k: set_off,
            heater_max_w: h_max,
        };
        let nodes = vec![
            mk(ThermalNodeId::OuterHullMli, 265.0, 95_000.0, 90.0, 405.0, 0.0, 0.0, 0.0),
            mk(ThermalNodeId::SolarArrays, 290.0, 18_000.0, 110.0, 400.0, 0.0, 0.0, 0.0),
            mk(ThermalNodeId::AvionicsBay, 286.0, 42_000.0, 253.0, 328.0, 265.0, 273.0, 45.0),
            mk(ThermalNodeId::BatteryPack, 288.0, 36_000.0, 273.15, 318.0, 279.0, 285.0, 65.0),
            mk(ThermalNodeId::LoxTank, 92.0, 1_260_000.0, 58.0, 120.0, 0.0, 0.0, 0.0),
            mk(ThermalNodeId::Lch4Tank, 113.0, 740_000.0, 92.0, 145.0, 0.0, 0.0, 0.0),
            mk(ThermalNodeId::CopvHe, 280.0, 16_000.0, 160.0, 340.0, 0.0, 0.0, 0.0),
            mk(ThermalNodeId::Vr900Chamber, 290.0, 24_000.0, 120.0, 2_050.0, 0.0, 0.0, 0.0),
            mk(ThermalNodeId::RcsQuad0, 274.0, 4_200.0, 240.0, 420.0, 246.0, 256.0, 10.0),
            mk(ThermalNodeId::RcsQuad1, 274.0, 4_200.0, 240.0, 420.0, 246.0, 256.0, 10.0),
            mk(ThermalNodeId::RcsQuad2, 274.0, 4_200.0, 240.0, 420.0, 246.0, 256.0, 10.0),
            mk(ThermalNodeId::RcsQuad3, 274.0, 4_200.0, 240.0, 420.0, 246.0, 256.0, 10.0),
        ];
        Self {
            nodes,
            radiator_damage_frac: 0.0,
            radiator_louver_open: 0.50,
            q_in_lox_w: 0.0,
            q_in_lch4_w: 0.0,
            total_heater_w: 0.0,
            lunar_surface_temp_k: 280.0,
            lunar_view_factor: 0.35,
            thermal_cycles_count: 0,
            prev_hull_hot: true,
            faces: Vec::new(),
            dust_coating_frac: 0.0,
            footpad_cond_q_w: 0.0,
        }
    }

    pub fn from_craft(pkg: &crate::craft::CraftPackage) -> Self {
        let mut s = Self::nova_c_nominal();
        s.faces = pkg
            .systems
            .thermal_faces
            .iter()
            .map(|f| {
                let n = f.normal_body;
                let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt().max(1e-9);
                ThermalFaceState {
                    id: f.id.clone(),
                    hardpoint_id: f.hardpoint_id.clone(),
                    surface_kind: f.surface_kind.clone(),
                    area_m2: f.area_m2.max(0.01),
                    alpha_solar: f.alpha_solar.clamp(0.01, 0.99),
                    eps_ir: f.eps_ir.clamp(0.01, 0.99),
                    heat_cap_j_k: f.heat_cap_j_k.max(100.0),
                    normal_body: [n[0] / len, n[1] / len, n[2] / len],
                    bus_conductance_w_k: f.bus_conductance_w_k.max(0.0),
                    temp_k: f.initial_temp_k.clamp(55.0, 440.0),
                    q_solar_w: 0.0,
                    q_lunar_ir_w: 0.0,
                    q_lunar_albedo_w: 0.0,
                    q_earthshine_w: 0.0,
                    q_rad_w: 0.0,
                    net_q_w: 0.0,
                    louver_open_frac: 0.50,
                    louver_stuck: false,
                }
            })
            .collect();
        s
    }

    pub fn node(&self, id: ThermalNodeId) -> &ThermalNode {
        &self.nodes[id as usize]
    }

    pub fn temp_k(&self, id: ThermalNodeId) -> f64 {
        self.nodes[id as usize].temp_k
    }

    pub fn face(&self, id: &str) -> Option<&ThermalFaceState> {
        self.faces.iter().find(|f| f.id == id)
    }

    /// Normalized engine bell radiative glow [0, 1] matching `render::plume::BellThermalState`.
    pub fn vr900_bell_heat(&self) -> f32 {
        let t = self.temp_k(ThermalNodeId::Vr900Chamber);
        ((t - 320.0) / 1_530.0).clamp(0.0, 1.0) as f32
    }

    pub fn battery_cold_lockout(&self) -> bool {
        self.temp_k(ThermalNodeId::BatteryPack) < 273.15
    }

    pub fn battery_overheat(&self) -> bool {
        self.temp_k(ThermalNodeId::BatteryPack) > 318.0
    }

    pub fn avionics_overheat(&self) -> bool {
        self.temp_k(ThermalNodeId::AvionicsBay) > 328.0
    }

    pub fn vr900_overheat(&self) -> bool {
        self.temp_k(ThermalNodeId::Vr900Chamber) > 1_950.0
    }

    pub fn rcs_overheat(&self) -> [bool; 4] {
        [
            self.temp_k(ThermalNodeId::RcsQuad0) > 420.0,
            self.temp_k(ThermalNodeId::RcsQuad1) > 420.0,
            self.temp_k(ThermalNodeId::RcsQuad2) > 420.0,
            self.temp_k(ThermalNodeId::RcsQuad3) > 420.0,
        ]
    }

    /// Advance thermostat hysteresis heaters and return total electric demand (W).
    pub fn compute_heater_demand(&mut self, heaters_powered: bool, preset: RealismPreset) -> f64 {
        if matches!(preset, RealismPreset::Simplified) || !heaters_powered {
            for n in &mut self.nodes {
                n.heater_w = 0.0;
                n.heater_on = false;
            }
            self.total_heater_w = 0.0;
            return 0.0;
        }
        let mut sum_w = 0.0;
        for n in &mut self.nodes {
            if n.heater_max_w <= 0.0 {
                continue;
            }
            if n.temp_k <= n.heater_set_on_k {
                n.heater_on = true;
            } else if n.temp_k >= n.heater_set_off_k {
                n.heater_on = false;
            }
            n.heater_w = if n.heater_on { n.heater_max_w } else { 0.0 };
            sum_w += n.heater_w;
        }
        self.total_heater_w = sum_w;
        sum_w
    }

    /// Backwards-compatible step delegating to `step_attitude` with identity attitude.
    pub fn step(&mut self, dt_s: f64, preset: RealismPreset, inp: ThermalStepInput) {
        self.step_attitude(dt_s, preset, inp, ThermalAttitudeExt::default());
    }

    /// Semi-implicit stabilized multi-node + per-face attitude-coupled thermal integration.
    /// Guarantees bounded, NaN-free temperatures across both 200 Hz physics and 28-day soak steps.
    pub fn step_attitude(
        &mut self,
        dt_s: f64,
        preset: RealismPreset,
        inp: ThermalStepInput,
        ext: ThermalAttitudeExt,
    ) {
        if dt_s <= 0.0 {
            return;
        }
        self.dust_coating_frac = ext.dust_coating_frac.clamp(0.0, 0.35);

        // Sync bulk cryo tank node temperatures from two-phase propulsion system.
        self.nodes[ThermalNodeId::LoxTank as usize].temp_k = inp.lox_temp_k;
        self.nodes[ThermalNodeId::Lch4Tank as usize].temp_k = inp.lch4_temp_k;

        // Compute lunar solid-angle view factor & sub-craft surface temperature.
        let r = (inp.pos_mci[0] * inp.pos_mci[0]
            + inp.pos_mci[1] * inp.pos_mci[1]
            + inp.pos_mci[2] * inp.pos_mci[2])
            .sqrt()
            .max(MOON_RADIUS_M);
        let r_hat = [inp.pos_mci[0] / r, inp.pos_mci[1] / r, inp.pos_mci[2] / r];
        let nadir_hat = [-r_hat[0], -r_hat[1], -r_hat[2]];
        let sn = (inp.sun_dir_mci[0] * inp.sun_dir_mci[0]
            + inp.sun_dir_mci[1] * inp.sun_dir_mci[1]
            + inp.sun_dir_mci[2] * inp.sun_dir_mci[2])
            .sqrt()
            .max(1e-9);
        let sun_hat = [
            inp.sun_dir_mci[0] / sn,
            inp.sun_dir_mci[1] / sn,
            inp.sun_dir_mci[2] / sn,
        ];
        let en = (ext.earth_dir_mci[0] * ext.earth_dir_mci[0]
            + ext.earth_dir_mci[1] * ext.earth_dir_mci[1]
            + ext.earth_dir_mci[2] * ext.earth_dir_mci[2])
            .sqrt()
            .max(1e-9);
        let earth_hat = [
            ext.earth_dir_mci[0] / en,
            ext.earth_dir_mci[1] / en,
            ext.earth_dir_mci[2] / en,
        ];
        let cos_subsolar = r_hat[0] * sun_hat[0] + r_hat[1] * sun_hat[1] + r_hat[2] * sun_hat[2];
        let sin_a = (MOON_RADIUS_M / r).clamp(0.0, 1.0);
        let f_moon = 0.5 * (1.0 - (1.0 - sin_a * sin_a).max(0.0).sqrt());
        let t_moon = 100.0 + 290.0 * cos_subsolar.max(0.0).powf(0.25);
        self.lunar_view_factor = f_moon;
        self.lunar_surface_temp_k = t_moon;

        if matches!(preset, RealismPreset::Simplified) {
            self.q_in_lox_w = 0.0;
            self.q_in_lch4_w = 0.0;
            self.total_heater_w = 0.0;
            self.footpad_cond_q_w = 0.0;
            return;
        }

        let max_h = if inp.main_throttle > 0.01 { 0.5 } else { 30.0 };
        let n_sub = (dt_s / max_h).ceil().clamp(1.0, 256.0) as usize;
        let h = dt_s / n_sub as f64;
        let vis = inp.eclipse_vis.clamp(0.0, 1.0);
        let rad_eff = (1.0 - self.radiator_damage_frac.clamp(0.0, 0.95)).max(0.05);
        let dust = self.dust_coating_frac;
        let footpad_g = if ext.landed_contacts > 0 {
            0.65 * (ext.landed_contacts.min(6) as f64 / 6.0)
        } else {
            0.0
        };

        let mut q_lox_acc = 0.0;
        let mut q_lch4_acc = 0.0;

        for _ in 0..n_sub {
            self.compute_heater_demand(inp.heaters_powered, preset);

            let t_hull = self.nodes[0].temp_k;
            let t_arr = self.nodes[1].temp_k;
            let t_avn = self.nodes[2].temp_k;
            let t_bat = self.nodes[3].temp_k;
            let t_lox = self.nodes[4].temp_k;
            let t_lch4 = self.nodes[5].temp_k;
            let t_copv = self.nodes[6].temp_k;
            let t_chm = self.nodes[7].temp_k;

            let louver = ((t_avn - 268.0) / 36.0).clamp(0.08, 0.92);
            self.radiator_louver_open = louver;

            // Attitude-coupled per-face exterior MLI/radiator exchange
            let mut q_faces_to_hull = 0.0;
            let mut j_faces_to_hull = 0.0;
            let mut q_faces_to_avn = 0.0;
            let mut j_faces_to_avn = 0.0;
            for f in &mut self.faces {
                let n_world = quat_rotate(ext.quat_body_to_mci, f.normal_body);
                let cos_sun = (n_world[0] * sun_hat[0]
                    + n_world[1] * sun_hat[1]
                    + n_world[2] * sun_hat[2])
                    .max(0.0);
                let cos_nadir = n_world[0] * nadir_hat[0]
                    + n_world[1] * nadir_hat[1]
                    + n_world[2] * nadir_hat[2];
                let f_moon_face = (f_moon * 0.5 * (1.0 + cos_nadir)).clamp(0.0, 1.0);
                let cos_earth = (n_world[0] * earth_hat[0]
                    + n_world[1] * earth_hat[1]
                    + n_world[2] * earth_hat[2])
                    .max(0.0);

                let alpha_eff = (f.alpha_solar + 0.35 * dust).min(0.92);
                let eps_eff = (f.eps_ir * (1.0 - 0.15 * dust)).max(0.04);

                let q_sun = alpha_eff * f.area_m2 * SOLAR_FLUX_W_M2 * cos_sun * vis;
                let q_alb = alpha_eff
                    * f.area_m2
                    * f_moon_face
                    * SOLAR_FLUX_W_M2
                    * LUNAR_ALBEDO
                    * cos_subsolar.max(0.0)
                    * vis;
                let q_ir = eps_eff
                    * f.area_m2
                    * f_moon_face
                    * SIGMA_SB
                    * (t_moon.powi(4) - f.temp_k.powi(4)).clamp(-800.0, 800.0);
                let q_earth = alpha_eff * f.area_m2 * 0.14 * cos_earth;
                let is_rad = f.surface_kind == "radiator";
                if is_rad && !f.louver_stuck {
                    f.louver_open_frac = ((t_avn - 285.0) / 20.0).clamp(0.10, 1.0);
                }
                let eps_louver = if is_rad {
                    (eps_eff * (0.35 + 0.65 * f.louver_open_frac)).max(0.04)
                } else {
                    eps_eff
                };
                let q_rad_k_l = eps_louver * f.area_m2 * (1.0 - f_moon_face) * SIGMA_SB;
                let q_rad = q_rad_k_l * (f.temp_k.powi(4) - T_SPACE_K.powi(4));

                let (t_bus, eff_g) = if is_rad {
                    (t_avn, f.bus_conductance_w_k * f.louver_open_frac * rad_eff)
                } else {
                    (t_hull, f.bus_conductance_w_k)
                };
                let q_cond = eff_g * (t_bus - f.temp_k);
                let q_net = q_sun + q_alb + q_ir + q_earth - q_rad + q_cond;
                let j_face = 4.0 * q_rad_k_l * f.temp_k.powi(3) + eff_g;

                f.q_solar_w = q_sun;
                f.q_lunar_albedo_w = q_alb;
                f.q_lunar_ir_w = q_ir;
                f.q_earthshine_w = q_earth;
                f.q_rad_w = q_rad;
                f.net_q_w = q_net;
                let dt_k = (h * q_net) / (f.heat_cap_j_k + h * j_face.max(0.0));
                f.temp_k = (f.temp_k + dt_k).clamp(55.0, 440.0);

                if is_rad {
                    q_faces_to_avn -= q_cond;
                    j_faces_to_avn += eff_g;
                } else {
                    q_faces_to_hull -= q_cond;
                    j_faces_to_hull += eff_g;
                }
            }

            // Footpad-to-regolith conduction during LANDED_REST / surface contact
            let q_footpad = footpad_g * (t_moon - t_hull);
            self.footpad_cond_q_w = q_footpad;

            // Environment fluxes on lumped bus nodes
            let q_lunar_ir_hull = f_moon
                * 0.85
                * 9.5
                * SIGMA_SB
                * (t_moon.powi(4) - t_hull.powi(4)).clamp(-1500.0, 1500.0);
            let q_lunar_alb_hull =
                f_moon * 0.24 * 9.5 * SOLAR_FLUX_W_M2 * LUNAR_ALBEDO * cos_subsolar.max(0.0) * vis;

            let q_sun_hull = 0.14 * 3.8 * SOLAR_FLUX_W_M2 * vis;
            let q_rad_hull_k = 0.06 * 9.5 * SIGMA_SB;
            let g_hull_lox = 0.042;
            let g_hull_lch4 = 0.032;
            let g_hull_avn = 0.62;
            let g_hull_copv = 0.24;
            let g_hull_arr = 0.45;
            let q_hull = q_sun_hull
                + q_lunar_ir_hull
                + q_lunar_alb_hull
                + q_footpad
                + q_faces_to_hull
                - q_rad_hull_k * (t_hull.powi(4) - T_SPACE_K.powi(4))
                + g_hull_avn * (t_avn - t_hull)
                + g_hull_copv * (t_copv - t_hull)
                + g_hull_arr * (t_arr - t_hull)
                + g_hull_lox * (t_lox - t_hull)
                + g_hull_lch4 * (t_lch4 - t_hull);
            let j_hull = 4.0 * q_rad_hull_k * t_hull.powi(3)
                + footpad_g
                + j_faces_to_hull
                + g_hull_avn
                + g_hull_copv
                + g_hull_arr
                + g_hull_lox
                + g_hull_lch4;

            // SolarArrays
            let q_sun_arr = (0.82 + 0.08 * dust) * 1.45 * SOLAR_FLUX_W_M2 * vis;
            let q_alb_arr =
                f_moon * 0.60 * 1.45 * SOLAR_FLUX_W_M2 * LUNAR_ALBEDO * cos_subsolar.max(0.0) * vis;
            let q_ir_arr = f_moon
                * 0.45
                * 2.6
                * SIGMA_SB
                * (t_moon.powi(4) - t_arr.powi(4)).clamp(-600.0, 600.0);
            let q_rad_arr_k = 0.84 * 2.6 * SIGMA_SB;
            let q_arr = q_sun_arr + q_alb_arr + q_ir_arr
                - q_rad_arr_k * (t_arr.powi(4) - T_SPACE_K.powi(4))
                + g_hull_arr * (t_hull - t_arr);
            let j_arr = 4.0 * q_rad_arr_k * t_arr.powi(3) + g_hull_arr;

            // AvionicsBay
            let rad_area_eff = 0.95 * louver * rad_eff;
            let q_rad_avn_k = 0.86 * rad_area_eff * SIGMA_SB;
            let g_avn_bat = 1.65;
            let q_avn = inp.avionics_waste_w + self.nodes[2].heater_w + q_faces_to_avn
                - q_rad_avn_k * (t_avn.powi(4) - T_SPACE_K.powi(4))
                + g_hull_avn * (t_hull - t_avn)
                + g_avn_bat * (t_bat - t_avn)
                + 0.012 * (t_chm - t_avn);
            let j_avn = 4.0 * q_rad_avn_k * t_avn.powi(3)
                + j_faces_to_avn
                + g_hull_avn
                + g_avn_bat
                + 0.012;

            // BatteryPack
            let q_bat = inp.battery_joule_w
                + self.nodes[3].heater_w
                + g_avn_bat * (t_avn - t_bat)
                + 0.14 * (t_hull - t_bat);
            let j_bat = g_avn_bat + 0.14;

            // Cryo tank heat leaks
            let soak_chm_lox = 0.018 * (t_chm - t_lox).max(0.0);
            let soak_chm_lch4 = 0.012 * (t_chm - t_lch4).max(0.0);
            let q_in_lox =
                (g_hull_lox * (t_hull - t_lox) + soak_chm_lox + 1.8 * f_moon * (t_moon / 300.0))
                    .max(0.4);
            let q_in_lch4 =
                (g_hull_lch4 * (t_hull - t_lch4) + soak_chm_lch4 + 1.1 * f_moon * (t_moon / 300.0))
                    .max(0.25);
            q_lox_acc += q_in_lox * h;
            q_lch4_acc += q_in_lch4 * h;

            // COPV Helium bottle
            let q_copv = g_hull_copv * (t_hull - t_copv) + 0.12 * (t_avn - t_copv);
            let j_copv = g_hull_copv + 0.12;

            // VR900 Chamber
            let thr = inp.main_throttle.clamp(0.0, 1.0);
            let q_comb = if thr > 0.01 {
                34_000.0 * (0.45 + 0.55 * thr)
            } else {
                0.0
            };
            let q_rad_chm_k = 0.72 * 0.42 * SIGMA_SB;
            let q_chm = q_comb
                - q_rad_chm_k * (t_chm.powi(4) - T_SPACE_K.powi(4))
                + 0.08 * (t_hull - t_chm);
            let j_chm = 4.0 * q_rad_chm_k * t_chm.powi(3) + 0.08;

            let update = |node: &mut ThermalNode, q: f64, j: f64, min_cl: f64, max_cl: f64| {
                node.net_q_w = q;
                let dt_k = (h * q) / (node.heat_cap_j_k + h * j.max(0.0));
                node.temp_k = (node.temp_k + dt_k).clamp(min_cl, max_cl);
            };
            update(&mut self.nodes[0], q_hull, j_hull, 60.0, 440.0);
            update(&mut self.nodes[1], q_arr, j_arr, 70.0, 430.0);
            update(&mut self.nodes[2], q_avn, j_avn, 180.0, 390.0);
            update(&mut self.nodes[3], q_bat, j_bat, 180.0, 370.0);
            self.nodes[4].net_q_w = q_in_lox - inp.cryocooler_w * 0.65;
            self.nodes[5].net_q_w = q_in_lch4 - inp.cryocooler_w * 0.35;
            update(&mut self.nodes[6], q_copv, j_copv, 110.0, 390.0);
            update(&mut self.nodes[7], q_chm, j_chm, 100.0, 2_200.0);

            for qi in 0..4 {
                let idx = ThermalNodeId::RcsQuad0 as usize + qi;
                let t_q = self.nodes[idx].temp_k;
                let q_fire = if inp.rcs_active_quads[qi] { 42.0 } else { 0.0 };
                let q_rad_k = 0.28 * 0.14 * SIGMA_SB;
                let q_net = q_fire + self.nodes[idx].heater_w
                    - q_rad_k * (t_q.powi(4) - T_SPACE_K.powi(4))
                    + 0.18 * (t_hull - t_q);
                let j_q = 4.0 * q_rad_k * t_q.powi(3) + 0.18;
                update(&mut self.nodes[idx], q_net, j_q, 140.0, 520.0);
            }
        }

        self.q_in_lox_w = q_lox_acc / dt_s;
        self.q_in_lch4_w = q_lch4_acc / dt_s;

        let hull_hot = self.nodes[0].temp_k > 250.0;
        if hull_hot != self.prev_hull_hot {
            self.thermal_cycles_count += 1;
            self.prev_hull_hot = hull_hot;
        }
    }
}

fn quat_rotate(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let t = [
        2.0 * (q[2] * v[2] - q[3] * v[1]),
        2.0 * (q[3] * v[0] - q[1] * v[2]),
        2.0 * (q[1] * v[1] - q[2] * v[0]),
    ];
    [
        v[0] + q[0] * t[0] + (q[2] * t[2] - q[3] * t[1]),
        v[1] + q[0] * t[1] + (q[3] * t[0] - q[1] * t[2]),
        v[2] + q[0] * t[2] + (q[1] * t[1] - q[2] * t[0]),
    ]
}
