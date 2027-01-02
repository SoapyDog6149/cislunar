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

    /// Opt-in Earth-proximity infrared (~237 W/m²) and albedo (~0.30 * 1361 W/m²)
    /// radiative heating coupled into `OuterHullMli` (node 0).
    /// Never invoked in lunar mode (preserves bit-exact lunar parity). Zero heap allocations.
    pub fn apply_earth_ir_albedo_flux(&mut self, alt_m: f64, sun_cos: f64, dt_s: f64) {
        if dt_s <= 0.0 || self.nodes.is_empty() {
            return;
        }
        let r_e = crate::earth_env::WGS84_A_M;
        let ratio = r_e / (r_e + alt_m.max(0.0));
        let view_factor = (ratio * ratio).clamp(0.0, 1.0);
        let earth_ir_w_m2 = 237.0 * view_factor;
        let earth_albedo_w_m2 = 0.30 * SOLAR_FLUX_W_M2 * view_factor * sun_cos.clamp(0.0, 1.0);
        // Representative outer shell area (m²) with MLI/coating eps=0.82, alpha=0.34.
        let q_abs_w = 12.0 * (0.82 * earth_ir_w_m2 + 0.34 * earth_albedo_w_m2);
        let hull = &mut self.nodes[0];
        hull.net_q_w += q_abs_w;
        let d_t = (q_abs_w * dt_s) / hull.heat_cap_j_k.max(1.0);
        hull.temp_k = (hull.temp_k + d_t).clamp(60.0, 440.0);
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

/// Number of 1D axial rings in the transient engine-nozzle thermal model
/// (chamber -> throat -> diverging bell -> exit plane).
pub const NOZZLE_THERMAL_RINGS: usize = 24;

/// Data-driven 1D axial nozzle thermal specification (loaded from `systems.toml` `[nozzle_thermal]`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct NozzleThermalSpec {
    pub wall_material: String,
    pub density_kg_m3: f64,
    pub thickness_m: f64,
    pub k_base_w_mk: f64,
    pub k_slope_w_mk2: f64,
    pub cp_base_j_kgk: f64,
    pub cp_slope_j_kgk2: f64,
    pub emissivity_base: f64,
    pub emissivity_slope: f64,
    /// Axial fraction [0..1] cooled regeneratively (0.0 = uncooled/radiative full bell).
    pub regen_end_frac: f64,
    pub regen_htc_w_m2k: f64,
    pub regen_coolant_k: f64,
    pub throat_radius_m: f64,
    pub exit_radius_m: f64,
    pub bell_length_m: f64,
    pub t_gas_k: f64,
}

impl Default for NozzleThermalSpec {
    fn default() -> Self {
        Self::vr900_default()
    }
}

impl NozzleThermalSpec {
    pub fn vr900_default() -> Self {
        Self {
            wall_material: "Inconel-718_regen / C-103_Nb_radiative".to_owned(),
            density_kg_m3: 8850.0,
            thickness_m: 0.00165,
            k_base_w_mk: 37.0,
            k_slope_w_mk2: 0.018,
            cp_base_j_kgk: 285.0,
            cp_slope_j_kgk2: 0.055,
            emissivity_base: 0.76,
            emissivity_slope: 0.00010,
            regen_end_frac: 0.10,
            regen_htc_w_m2k: 1950.0,
            regen_coolant_k: 135.0,
            throat_radius_m: 0.0233,
            exit_radius_m: 0.208,
            bell_length_m: 0.594,
            t_gas_k: 3280.0,
        }
    }

    pub fn from_def(d: &crate::craft::NozzleThermalDef) -> Self {
        Self {
            wall_material: d.wall_material.clone(),
            density_kg_m3: d.density_kg_m3.max(1000.0),
            thickness_m: d.thickness_m.clamp(0.0003, 0.025),
            k_base_w_mk: d.k_base_w_mk.max(1.0),
            k_slope_w_mk2: d.k_slope_w_mk2,
            cp_base_j_kgk: d.cp_base_j_kgk.max(100.0),
            cp_slope_j_kgk2: d.cp_slope_j_kgk2,
            emissivity_base: d.emissivity_base.clamp(0.1, 0.98),
            emissivity_slope: d.emissivity_slope,
            regen_end_frac: d.regen_end_frac.clamp(0.0, 0.95),
            regen_htc_w_m2k: d.regen_htc_w_m2k.max(0.0),
            regen_coolant_k: d.regen_coolant_k.clamp(80.0, 600.0),
            throat_radius_m: d.throat_radius_m.max(0.01),
            exit_radius_m: d.exit_radius_m.max(d.throat_radius_m * 1.2),
            bell_length_m: d.bell_length_m.max(0.10),
            t_gas_k: d.t_gas_k.clamp(800.0, 4000.0),
        }
    }

    #[inline]
    pub fn k_w_mk(&self, t_k: f64) -> f64 {
        (self.k_base_w_mk + self.k_slope_w_mk2 * (t_k - 300.0)).clamp(5.0, 250.0)
    }

    #[inline]
    pub fn cp_j_kgk(&self, t_k: f64) -> f64 {
        (self.cp_base_j_kgk + self.cp_slope_j_kgk2 * (t_k - 300.0)).clamp(150.0, 1500.0)
    }

    #[inline]
    pub fn emissivity(&self, t_k: f64) -> f64 {
        (self.emissivity_base + self.emissivity_slope * (t_k - 300.0)).clamp(0.20, 0.95)
    }

    /// Rao-style parabolic diverging bell radius profile r(s) for s in [0, 1]
    /// (s = 0.0: throat neck r_t with A/A*=1.0; s = 1.0: exit plane r_e).
    #[inline]
    pub fn radius_at(&self, s: f64) -> f64 {
        let rt = self.throat_radius_m;
        let re = self.exit_radius_m;
        let u = s.clamp(0.0, 1.0);
        // Parabolic Rao bell: rapid initial expansion past throat, gentler near exit
        let shape = 1.0 - (1.0 - u).powf(1.55);
        rt + (re - rt) * shape
    }

    /// Axial wall thickness profile (m): thicker structural throat/upper collar (~3.1 mm)
    /// tapering smoothly to a thin radiatively cooled diverging skirt/exit (~0.85 mm).
    #[inline]
    pub fn local_thickness_m(&self, s: f64) -> f64 {
        let u = s.clamp(0.0, 1.0);
        let t_throat = (self.thickness_m * 1.90).clamp(0.0022, 0.0045);
        let t_exit = (self.thickness_m * 0.52).clamp(0.0007, 0.0014);
        let blend = (u / 0.45).clamp(0.0, 1.0);
        let sm = blend * blend * (3.0 - 2.0 * blend);
        t_throat + (t_exit - t_throat) * sm
    }
}

/// Allocation-free 1D axial transient nozzle thermal state (`NOZZLE_THERMAL_RINGS = 24`).
///
/// Steps `m_i * cp(T_i) * dT_i/dt = q_gas(P_c, O/F, throttle, A/A*) + q_cond - eps*sigma*A_rad*(T^4 - T_space^4) - q_regen`
/// with zero heap allocations and tracks `peak_temp_k` for persistent heat-tint oxidation.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct NozzleThermalState {
    pub spec: NozzleThermalSpec,
    /// Exterior / bulk wall temperature per axial ring (K), s = 0 (chamber/throat) .. s = 1 (exit).
    pub temp_k: [f32; NOZZLE_THERMAL_RINGS],
    /// Hot inner-liner surface temperature per axial ring (K), slightly above `temp_k` during active burn.
    pub inner_temp_k: [f32; NOZZLE_THERMAL_RINGS],
    /// Persistent maximum achieved wall temperature per ring (K) for metallic heat-tint oxidation.
    pub peak_temp_k: [f32; NOZZLE_THERMAL_RINGS],
    /// Cumulative active firing duration (s).
    pub burn_time_s: f64,
    /// Time elapsed since last MECO (s).
    pub time_since_meco_s: f64,
}

impl Default for NozzleThermalState {
    fn default() -> Self {
        Self::new(NozzleThermalSpec::vr900_default(), 220.0)
    }
}


/// Exact supersonic branch (M >= 1) solver for the 1D isentropic area-Mach relation:
/// `A/A* = (1/M) * [ (2/(gamma+1)) * (1 + ((gamma-1)/2)*M^2) ]^((gamma+1)/(2*(gamma-1)))`
/// Zero heap allocations; 8-iteration damped Newton-Raphson converges to < 1e-9.
#[inline]
pub fn solve_supersonic_mach(area_ratio: f64, gamma: f64) -> f64 {
    let ar = area_ratio.max(1.0);
    if ar <= 1.00001 {
        return 1.0;
    }
    let gp1 = gamma + 1.0;
    let gm1 = (gamma - 1.0).max(1e-4);
    let exp = gp1 / (2.0 * gm1);
    let inv_gp1_2 = 2.0 / gp1;
    // Analytic supersonic initial guess
    let mut m = (1.0 + 1.65 * (ar - 1.0).powf(0.42)).max(1.02);
    for _ in 0..8 {
        let m2 = m * m;
        let term = inv_gp1_2 * (1.0 + 0.5 * gm1 * m2);
        let f_m = term.powf(exp) / m;
        let err = f_m - ar;
        if err.abs() < 1e-7 * ar {
            break;
        }
        // d(A/A*)/dM = (A/A*) * (M^2 - 1) / (M * (1 + 0.5*(gamma-1)*M^2))
        let df_dm = f_m * (m2 - 1.0) / (m * (1.0 + 0.5 * gm1 * m2)).max(1e-6);
        let step = (err / df_dm.max(1e-6)).clamp(-0.8 * m, 0.8 * m);
        m = (m - step).max(1.0001);
    }
    m
}

/// Adiabatic wall / turbulent recovery gas temperature along isentropic supersonic expansion:
/// `T_aw(M) = T_c * (1 + r * ((gamma-1)/2) * M^2) / (1 + ((gamma-1)/2) * M^2)`
#[inline]
pub fn recovery_temp_k(t_c_k: f64, mach: f64, gamma: f64, recovery_factor: f64) -> f64 {
    let gm1_2_m2 = 0.5 * (gamma - 1.0) * mach * mach;
    t_c_k * (1.0 + recovery_factor * gm1_2_m2) / (1.0 + gm1_2_m2)
}

/// Visible-band (650 nm red-orange) relative Planck blackbody radiance for unit tests & diagnostics.
#[inline]
pub fn visible_planck_rel(temp_k: f64, eps: f64) -> f64 {
    if temp_k < 500.0 {
        return 0.0;
    }
    // c2 / 650 nm = 22,135 K; normalized to T_ref = 1750 K
    let exponent = 22_135.0 * (1.0 / 1750.0 - 1.0 / temp_k);
    (eps * exponent.exp()).max(0.0)
}

impl NozzleThermalState {
    pub fn new(spec: NozzleThermalSpec, initial_temp_k: f32) -> Self {
        let t0 = initial_temp_k.clamp(80.0, 600.0);
        Self {
            spec,
            temp_k: [t0; NOZZLE_THERMAL_RINGS],
            inner_temp_k: [t0; NOZZLE_THERMAL_RINGS],
            peak_temp_k: [t0; NOZZLE_THERMAL_RINGS],
            burn_time_s: 0.0,
            time_since_meco_s: 0.0,
        }
    }

    pub fn from_craft(pkg: &crate::craft::CraftPackage) -> Self {
        let spec = pkg
            .systems
            .nozzle_thermal
            .as_ref()
            .map(NozzleThermalSpec::from_def)
            .unwrap_or_else(NozzleThermalSpec::vr900_default);
        Self::new(spec, 220.0)
    }

    /// Peak current wall temperature across all 24 rings (K).
    #[inline]
    pub fn max_temp_k(&self) -> f32 {
        let mut m = 0.0_f32;
        for &t in &self.temp_k {
            if t > m {
                m = t;
            }
        }
        m
    }

    /// Normalized 0..1 legacy `bell_heat` scalar derived from the hottest radiating ring.
    #[inline]
    pub fn normalized_bell_heat(&self) -> f32 {
        let tmax = self.max_temp_k();
        ((tmax - 650.0) / 1350.0).clamp(0.0, 1.0)
    }

    /// Zero-allocation semi-implicit 1D axial transient step.
    ///
    /// - `dt_s`: timestep (s), internally sub-stepped to `<= 0.025 s` for stability.
    /// - `throttle`: active main-engine throttle in `[0, 1]`.
    /// - `chamber_pressure_bar`: instantaneous chamber pressure (bar, nominal ~45 bar).
    /// - `of_ratio`: instantaneous oxidizer/fuel mass ratio (nominal ~3.5 for LOX/LCH4).
    pub fn step(
        &mut self,
        dt_s: f64,
        throttle: f64,
        chamber_pressure_bar: f64,
        of_ratio: f64,
    ) {
        if !dt_s.is_finite() || dt_s <= 0.0 {
            return;
        }
        let thr = throttle.clamp(0.0, 1.0);
        let firing = thr > 0.01;
        if firing {
            self.burn_time_s += dt_s;
            self.time_since_meco_s = 0.0;
        } else if self.burn_time_s > 0.0 {
            self.time_since_meco_s += dt_s;
        }

        let n = NOZZLE_THERMAL_RINGS;
        let dx = self.spec.bell_length_m / (n as f64);
        let pc_ratio = (chamber_pressure_bar.max(1.0) / 45.0).clamp(0.15, 2.5);
        // O/F mixture modifier: stoichiometric peak near ~3.6 for LOX/LCH4, cooler rich/lean
        let of_delta = (of_ratio - 3.55).abs();
        let of_factor = (1.0 - 0.045 * of_delta * of_delta).clamp(0.75, 1.05);
        let rt = self.spec.throat_radius_m;

        // Precompute geometric ring areas, local area ratios, isentropic Mach, and masses (0 allocs)
        const GAMMA_EXHAUST: f64 = 1.22; // LOX/LCH4 vacuum exhaust ratio of specific heats
        const RECOVERY_R: f64 = 0.89;    // Turbulent boundary-layer recovery factor Pr^(1/3)
        const BARTZ_OMEGA: f64 = 0.68;   // Film-temperature property exponent (T_c / T_film)^omega
        let mut r_ring = [0.0_f64; NOZZLE_THERMAL_RINGS];
        let mut a_surf = [0.0_f64; NOZZLE_THERMAL_RINGS];
        let mut a_cross = [0.0_f64; NOZZLE_THERMAL_RINGS];
        let mut mass = [0.0_f64; NOZZLE_THERMAL_RINGS];
        let mut s_ring = [0.0_f64; NOZZLE_THERMAL_RINGS];
        let mut area_ratio_ring = [1.0_f64; NOZZLE_THERMAL_RINGS];
        let mut t_aw_ring = [0.0_f64; NOZZLE_THERMAL_RINGS];
        let t_c_eff = self.spec.t_gas_k * of_factor;
        for i in 0..n {
            let s = (i as f64 + 0.5) / (n as f64);
            s_ring[i] = s;
            let r = self.spec.radius_at(s);
            r_ring[i] = r;
            let ar = (r / rt).powi(2).max(1.0);
            area_ratio_ring[i] = ar;
            let mach = solve_supersonic_mach(ar, GAMMA_EXHAUST);
            t_aw_ring[i] = recovery_temp_k(t_c_eff, mach, GAMMA_EXHAUST, RECOVERY_R);
            let circ = std::f64::consts::TAU * r;
            let local_thick = self.spec.local_thickness_m(s);
            a_surf[i] = circ * dx;
            a_cross[i] = circ * local_thick;
            mass[i] = (self.spec.density_kg_m3 * circ * local_thick * dx).max(1e-4);
        }

        let substeps = (dt_s / 0.025).ceil().clamp(1.0, 2000.0) as usize;
        let h = dt_s / (substeps as f64);
        let mut t_cur = [0.0_f64; NOZZLE_THERMAL_RINGS];
        for i in 0..n {
            t_cur[i] = (self.temp_k[i] as f64).clamp(60.0, 3200.0);
        }
        let mut t_next = t_cur;
        let mut q_gas_last = [0.0_f64; NOZZLE_THERMAL_RINGS];

        for _ in 0..substeps {
            for i in 0..n {
                let t_i = t_cur[i];
                let s = s_ring[i];
                let cp = self.spec.cp_j_kgk(t_i);
                let eps = self.spec.emissivity(t_i);
                let area_ratio = area_ratio_ring[i];

                // 1) Physical Bartz convective gas heat flux:
                //    h_g(s) = h_g0 * (A*/A(s))^0.90 * (T_c / T_film)^omega
                let (q_gas_w, h_gas_lin) = if firing {
                    let t_aw = t_aw_ring[i];
                    let t_film = (0.5 * (t_i + t_aw)).max(400.0);
                    let sigma_film = (t_c_eff / t_film).clamp(0.5, 4.0).powf(BARTZ_OMEGA);
                    let h_base = 1750.0 * pc_ratio.powf(0.8) * thr.powf(0.82);
                    let h_gas = h_base * area_ratio.powf(-0.90) * sigma_film;
                    let q_flux = (h_gas * (t_aw - t_i)).max(0.0);
                    q_gas_last[i] = q_flux;
                    (q_flux * a_surf[i], h_gas * a_surf[i])
                } else {
                    q_gas_last[i] = 0.0;
                    (0.0, 0.0)
                };

                // 2) Regenerative cooling on upstream chamber/throat manifold (active during firing)
                let (q_regen_w, h_regen_lin) =
                    if firing && self.spec.regen_end_frac > 0.0 && s < self.spec.regen_end_frac {
                        let edge = ((self.spec.regen_end_frac - s) / 0.04).clamp(0.0, 1.0);
                        let h_r = self.spec.regen_htc_w_m2k * thr.powf(0.75) * edge;
                        let q_r = h_r * (t_i - self.spec.regen_coolant_k).max(0.0) * a_surf[i];
                        (q_r, h_r * a_surf[i])
                    } else {
                        (0.0, 0.0)
                    };

                // 3) 1D axial conduction between adjacent rings
                let mut q_cond_w = 0.0;
                let mut j_cond = 0.0;
                if i > 0 {
                    let k_m = 0.5 * (self.spec.k_w_mk(t_i) + self.spec.k_w_mk(t_cur[i - 1]));
                    let a_m = 0.5 * (a_cross[i] + a_cross[i - 1]);
                    let g = k_m * a_m / dx;
                    q_cond_w += g * (t_cur[i - 1] - t_i);
                    j_cond += g;
                }
                if i + 1 < n {
                    let k_p = 0.5 * (self.spec.k_w_mk(t_i) + self.spec.k_w_mk(t_cur[i + 1]));
                    let a_p = 0.5 * (a_cross[i] + a_cross[i + 1]);
                    let g = k_p * a_p / dx;
                    q_cond_w += g * (t_cur[i + 1] - t_i);
                    j_cond += g;
                }

                // 4) Radiative cooling to deep space (outer surface + inner cavity view factor near exit)
                let inner_vf = if firing { 0.08 * s * s } else { 0.14 + 0.42 * s * s };
                let rad_factor = eps * SIGMA_SB * a_surf[i] * (1.0 + inner_vf);
                let q_rad_w = rad_factor * (t_i.powi(4) - T_SPACE_K.powi(4));
                let j_rad = 4.0 * rad_factor * t_i.powi(3);

                let q_net = q_gas_w + q_cond_w - q_rad_w - q_regen_w;
                let j_tot = h_gas_lin + h_regen_lin + j_cond + j_rad;
                let cap = mass[i] * cp;
                let dt_k = (h * q_net) / (cap + h * j_tot.max(0.0));
                let t_u = (t_i + dt_k).clamp(60.0, 2900.0);
                t_next[i] = if t_u.is_finite() { t_u } else { t_i };
            }
            t_cur = t_next;
        }

        for i in 0..n {
            let tw = t_cur[i] as f32;
            self.temp_k[i] = tw;
            // Through-wall temperature gradient: inner liner is hotter during active burn
            // dT = q_gas * thickness / k(T)
            let k_w = self.spec.k_w_mk(t_cur[i]);
            let dt_inner = if firing {
                let lt = self.spec.local_thickness_m(s_ring[i]);
                ((q_gas_last[i] * lt / k_w) * 1.15).clamp(0.0, 260.0) as f32
            } else {
                // Post-MECO: inner liner equilibrates rapidly toward bulk wall temp
                ((self.inner_temp_k[i] - tw).max(0.0) * (-dt_s / 1.5).exp() as f32).clamp(0.0, 120.0)
            };
            self.inner_temp_k[i] = (tw + dt_inner).clamp(60.0, 3100.0);
            if tw > self.peak_temp_k[i] {
                self.peak_temp_k[i] = tw;
            }
        }
    }
}
