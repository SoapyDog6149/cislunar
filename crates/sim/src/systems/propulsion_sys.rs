//! Multi-species cryogenic propellant tanks (LOX/LCH4), two-phase thermodynamics,
//! PRV hysteresis venting, COPV helium pressurization, microgravity ullage settling,
//! feedline chilldown, igniter budget, and 4-quad RCS manifold isolation valves.

use serde::{Deserialize, Serialize};

use crate::constants::G0_M_S2;
use crate::systems::campaign_contract::{ResourceId, VehicleSpec};
use crate::systems::RealismPreset;

const R_UNIVERSAL: f64 = 8.314_462_618;
const M_HE_KG_MOL: f64 = 0.004_002_602;
const PA_PER_BAR: f64 = 100_000.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum ValveState {
    Open,
    Closed,
    StuckOpen,
    StuckClosed,
    Leaking,
}

fn default_valve_pos() -> f64 { 1.0 }
fn default_valve_open_s() -> f64 { 0.18 }
fn default_valve_close_s() -> f64 { 0.12 }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Valve {
    pub id: String,
    pub state: ValveState,
    /// Normalized mechanical travel [0.0 = closed, 1.0 = open].
    #[serde(default = "default_valve_pos")]
    pub position: f64,
    /// Nominal solenoid/motor open travel time at 293 K (s).
    #[serde(default = "default_valve_open_s")]
    pub open_time_s: f64,
    /// Nominal close travel time at 293 K (s).
    #[serde(default = "default_valve_close_s")]
    pub close_time_s: f64,
}

impl Valve {
    pub fn open(id: &str) -> Self {
        Self {
            id: id.to_owned(),
            state: ValveState::Open,
            position: 1.0,
            open_time_s: default_valve_open_s(),
            close_time_s: default_valve_close_s(),
        }
    }

    /// Cold-soak actuation sluggishness multiplier (>= 1.0; up to 2.5x below 120 K).
    pub fn cold_sluggishness(temp_k: f64) -> f64 {
        if temp_k >= 200.0 {
            1.0
        } else {
            (1.0 + ((200.0 - temp_k) / 80.0).clamp(0.0, 1.5)).min(2.5)
        }
    }

    /// Advance finite-rate solenoid/motor valve travel toward commanded state.
    pub fn step_actuation(&mut self, dt_s: f64, temp_k: f64) {
        if dt_s <= 0.0 {
            return;
        }
        let target = match self.state {
            ValveState::Open | ValveState::StuckOpen => 1.0,
            ValveState::Closed | ValveState::StuckClosed => 0.0,
            ValveState::Leaking => 0.15,
        };
        let slug = Self::cold_sluggishness(temp_k);
        let travel_s = if target > self.position {
            self.open_time_s.max(1e-3) * slug
        } else {
            self.close_time_s.max(1e-3) * slug
        };
        let max_delta = dt_s / travel_s;
        if (target - self.position).abs() <= max_delta {
            self.position = target;
        } else {
            self.position += (target - self.position).signum() * max_delta;
        }
        self.position = self.position.clamp(0.0, 1.0);
    }

    pub fn is_passing(&self) -> bool {
        matches!(
            self.state,
            ValveState::Open | ValveState::StuckOpen | ValveState::Leaking
        )
    }

    pub fn is_forced_open(&self) -> bool {
        matches!(self.state, ValveState::StuckOpen)
    }

    pub fn is_leaking(&self) -> bool {
        matches!(self.state, ValveState::Leaking)
    }

    pub fn set_commanded_open(&mut self, open: bool) -> bool {
        match self.state {
            ValveState::StuckOpen | ValveState::StuckClosed => false,
            ValveState::Leaking => {
                // Closing an upstream latch valve isolates a leaking manifold.
                if !open {
                    self.state = ValveState::Closed;
                }
                true
            }
            ValveState::Open | ValveState::Closed => {
                self.state = if open {
                    ValveState::Open
                } else {
                    ValveState::Closed
                };
                true
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum CryoSpecies {
    Lox,
    Lch4,
    Lh2,
}

impl CryoSpecies {
    pub const fn resource_id(self) -> ResourceId {
        match self {
            CryoSpecies::Lox => ResourceId::Lox,
            CryoSpecies::Lch4 => ResourceId::Lch4,
            CryoSpecies::Lh2 => ResourceId::Lh2,
        }
    }

    pub const fn t_boil_1atm_k(self) -> f64 {
        match self {
            CryoSpecies::Lox => 90.19,
            CryoSpecies::Lch4 => 111.66,
            CryoSpecies::Lh2 => 20.27,
        }
    }

    pub const fn t_triple_k(self) -> f64 {
        match self {
            CryoSpecies::Lox => 54.36,
            CryoSpecies::Lch4 => 90.69,
            CryoSpecies::Lh2 => 13.80,
        }
    }

    pub const fn t_crit_k(self) -> f64 {
        match self {
            CryoSpecies::Lox => 154.58,
            CryoSpecies::Lch4 => 190.56,
            CryoSpecies::Lh2 => 32.94,
        }
    }

    pub const fn h_fg_ref_j_kg(self) -> f64 {
        match self {
            CryoSpecies::Lox => 213_000.0,
            CryoSpecies::Lch4 => 510_000.0,
            CryoSpecies::Lh2 => 446_000.0,
        }
    }

    pub const fn rho_liq_kg_m3(self) -> f64 {
        match self {
            CryoSpecies::Lox => 1_141.0,
            CryoSpecies::Lch4 => 422.4,
            CryoSpecies::Lh2 => 70.85,
        }
    }

    pub const fn cp_liq_j_kg_k(self) -> f64 {
        match self {
            CryoSpecies::Lox => 1_700.0,
            CryoSpecies::Lch4 => 3_480.0,
            CryoSpecies::Lh2 => 9_700.0,
        }
    }

    pub const fn molar_mass_kg_mol(self) -> f64 {
        match self {
            CryoSpecies::Lox => 0.031_998_8,
            CryoSpecies::Lch4 => 0.016_042_5,
            CryoSpecies::Lh2 => 0.002_015_9,
        }
    }

    /// Monotone Clausius-Clapeyron saturation pressure (bar) at temperature `t_k`.
    pub fn p_sat_bar(self, t_k: f64) -> f64 {
        let t = t_k.clamp(self.t_triple_k(), self.t_crit_k());
        let p_ref = 1.013_25;
        let t_ref = self.t_boil_1atm_k();
        let coeff = self.h_fg_ref_j_kg() * self.molar_mass_kg_mol() / R_UNIVERSAL;
        (p_ref * (coeff * (1.0 / t_ref - 1.0 / t)).exp()).clamp(0.01, 50.0)
    }

    /// Analytical inverse Clausius-Clapeyron saturation temperature `T_sat(P)` (K).
    pub fn t_sat_k(self, p_bar: f64) -> f64 {
        let p = p_bar.clamp(0.01, 50.0);
        let p_ref = 1.013_25;
        let t_ref = self.t_boil_1atm_k();
        let coeff = self.h_fg_ref_j_kg() * self.molar_mass_kg_mol() / R_UNIVERSAL;
        let inv_t = 1.0 / t_ref - (p / p_ref).ln() / coeff;
        (1.0 / inv_t.max(1e-6)).clamp(self.t_triple_k(), self.t_crit_k())
    }

    /// Watson latent heat of vaporization `h_fg(T)` (J/kg).
    pub fn h_fg_j_kg(self, t_k: f64) -> f64 {
        let tc = self.t_crit_k();
        let t_ref = self.t_boil_1atm_k();
        let t = t_k.clamp(self.t_triple_k(), tc - 0.5);
        let num = ((tc - t) / tc).max(1e-4);
        let den = ((tc - t_ref) / tc).max(1e-4);
        (self.h_fg_ref_j_kg() * (num / den).powf(0.38)).max(20_000.0)
    }
}

/// Two-phase cryogenic storage tank with Dalton ullage pressure and PRV hysteresis venting.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CryoTank {
    pub id: String,
    pub species: CryoSpecies,
    pub liquid_kg: f64,
    pub vapor_kg: f64,
    pub ullage_he_kg: f64,
    pub residual_trapped_kg: f64,
    pub tank_volume_m3: f64,
    pub temp_k: f64,
    pub pressure_bar: f64,
    pub prv_crack_bar: f64,
    pub prv_reseat_bar: f64,
    pub prv_open: bool,
    pub manual_vent: bool,
    pub prv_fault_stuck_open: bool,
    pub boiloff_rate_kg_s: f64,
    pub vent_rate_kg_s: f64,
    pub cumulative_boiloff_kg: f64,
    pub cumulative_vented_kg: f64,
    pub pos_body_m: [f64; 3],
    pub vent_dir_body: [f64; 3],
    pub last_q_net_w: f64,
    #[serde(default)]
    pub surface_film_temp_k: f64,
    #[serde(default)]
    pub ullage_temp_k: f64,
    #[serde(default = "default_h_cond")]
    pub h_cond_w_m2_k: f64,
    #[serde(default = "default_interface_area")]
    pub interface_area_m2: f64,
    #[serde(default)]
    pub evap_cond_rate_kg_s: f64,
    #[serde(default)]
    pub last_strat_mix_dp_bar: f64,
}

fn default_h_cond() -> f64 { 260.0 }
fn default_interface_area() -> f64 { 0.42 }

#[derive(Clone, Copy, Debug, Default)]
pub struct VentStepOutput {
    pub vented_kg: f64,
    pub vented_he_kg: f64,
    pub force_body_n: [f64; 3],
    pub torque_body_nm: [f64; 3],
    pub prv_opened_edge: bool,
}

impl CryoTank {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        id: &str,
        species: CryoSpecies,
        total_prop_kg: f64,
        initial_vapor_kg: f64,
        initial_ullage_he_kg: f64,
        residual_trapped_kg: f64,
        tank_volume_m3: f64,
        temp_k: f64,
        pos_body_m: [f64; 3],
        vent_dir_body: [f64; 3],
    ) -> Self {
        let vapor_kg = initial_vapor_kg.clamp(0.0, total_prop_kg * 0.25);
        let liquid_kg = (total_prop_kg - vapor_kg).max(0.0);
        let mut tank = Self {
            id: id.to_owned(),
            species,
            liquid_kg,
            vapor_kg,
            ullage_he_kg: initial_ullage_he_kg.max(0.0),
            residual_trapped_kg: residual_trapped_kg.max(0.0),
            tank_volume_m3: tank_volume_m3.max(0.05),
            temp_k,
            pressure_bar: 1.0,
            prv_crack_bar: 4.20,
            prv_reseat_bar: 3.85,
            prv_open: false,
            manual_vent: false,
            prv_fault_stuck_open: false,
            boiloff_rate_kg_s: 0.0,
            vent_rate_kg_s: 0.0,
            cumulative_boiloff_kg: 0.0,
            cumulative_vented_kg: 0.0,
            pos_body_m,
            vent_dir_body,
            last_q_net_w: 0.0,
            surface_film_temp_k: temp_k,
            ullage_temp_k: temp_k,
            h_cond_w_m2_k: default_h_cond(),
            interface_area_m2: default_interface_area(),
            evap_cond_rate_kg_s: 0.0,
            last_strat_mix_dp_bar: 0.0,
        };
        tank.recompute_pressure();
        tank
    }

    pub fn total_prop_kg(&self) -> f64 {
        self.liquid_kg + self.vapor_kg
    }

    pub fn usable_liquid_kg(&self, enforce_residuals: bool) -> f64 {
        if enforce_residuals {
            (self.liquid_kg - self.residual_trapped_kg).max(0.0)
        } else {
            self.liquid_kg.max(0.0)
        }
    }

    pub fn ullage_volume_m3(&self) -> f64 {
        let v_liq = self.liquid_kg.max(0.0) / self.species.rho_liq_kg_m3();
        (self.tank_volume_m3 - v_liq).max(0.015 * self.tank_volume_m3)
    }

    pub fn fill_fraction(&self) -> f64 {
        let v_liq = self.liquid_kg.max(0.0) / self.species.rho_liq_kg_m3();
        (v_liq / self.tank_volume_m3).clamp(0.0, 1.0)
    }

    pub fn t_sat_k(&self) -> f64 {
        self.species.t_sat_k(self.pressure_bar)
    }

    pub fn recompute_pressure(&mut self) {
        let v_u = self.ullage_volume_m3();
        let n_vap = self.vapor_kg.max(0.0) / self.species.molar_mass_kg_mol();
        let n_he = self.ullage_he_kg.max(0.0) / M_HE_KG_MOL;
        let t_avg = if self.surface_film_temp_k > 1.0 {
            let t_film = self.surface_film_temp_k.max(self.temp_k);
            0.5 * (self.temp_k + t_film)
        } else {
            self.temp_k
        };
        let t_gas = t_avg.max(self.species.t_triple_k());
        let p_vap_bar = (n_vap * R_UNIVERSAL * t_gas / v_u) / PA_PER_BAR;
        let p_he_bar = (n_he * R_UNIVERSAL * t_gas / v_u) / PA_PER_BAR;
        let p_sat_floor = if self.liquid_kg > 1e-4 {
            self.species.p_sat_bar(self.temp_k) * 0.25
        } else {
            0.0
        };
        self.pressure_bar = (p_vap_bar + p_he_bar).max(p_sat_floor).clamp(0.0, 60.0);
    }

    /// Coupled 2-zone cryo liquid + ullage surface-film mass/energy transfer:
    /// - Zero-g coast warms the surface film & ullage above bulk (self-pressurization).
    /// - Axial settling acceleration (+H pulse or main burn) triggers convective mixing &
    ///   finite-rate condensation (h_cond), collapsing stratified ullage pressure.
    pub fn step_stratification(
        &mut self,
        q_in_w: f64,
        axial_accel_m_s2: f64,
        dt_s: f64,
        allow_boiloff: bool,
    ) {
        if dt_s <= 0.0 {
            return;
        }
        if !allow_boiloff {
            self.surface_film_temp_k = self.temp_k;
            self.ullage_temp_k = self.temp_k;
            self.evap_cond_rate_kg_s = 0.0;
            self.last_strat_mix_dp_bar = 0.0;
            return;
        }
        if self.surface_film_temp_k <= 1.0 {
            self.surface_film_temp_k = self.temp_k;
        }
        if self.ullage_temp_k <= 1.0 {
            self.ullage_temp_k = self.surface_film_temp_k;
        }
        let p_before = self.pressure_bar;
        let max_t = self.species.t_crit_k() - 1.0;
        let h_fg = self.species.h_fg_j_kg(self.temp_k).max(50_000.0);
        let h_cond = self.h_cond_w_m2_k.max(10.0);
        let area = self.interface_area_m2.max(0.05);

        if axial_accel_m_s2 >= 0.05 {
            // Convective mixing under axial acceleration: warm ullage/film mixes into cold bulk.
            let mix_tau = (12.0 / (1.0 + 0.4 * axial_accel_m_s2)).clamp(2.5, 18.0);
            let alpha = 1.0 - (-dt_s / mix_tau).exp();
            let d_t_film = self.surface_film_temp_k - self.temp_k;
            self.surface_film_temp_k += (self.temp_k - self.surface_film_temp_k) * alpha;
            self.ullage_temp_k += (self.temp_k - self.ullage_temp_k) * (1.0 - (-dt_s / (mix_tau * 1.4)).exp());

            // Finite-rate condensation collapses excess vapor when warm ullage contacts cold bulk.
            if d_t_film > 0.05 && self.vapor_kg > 1e-4 {
                let q_cond_w = h_cond * area * d_t_film * (1.0 + 0.6 * axial_accel_m_s2.min(5.0));
                let m_dot_cond = (q_cond_w / h_fg).min(self.vapor_kg / dt_s.max(1e-3) * 0.45);
                let dm = (m_dot_cond * dt_s).min(self.vapor_kg * 0.45);
                self.vapor_kg = (self.vapor_kg - dm).max(0.0);
                self.liquid_kg += dm;
                self.evap_cond_rate_kg_s = -m_dot_cond; // negative = condensation
            } else {
                self.evap_cond_rate_kg_s = 0.0;
            }
        } else {
            // Zero-g coast stratification drives self-pressurization (+2..12 K) & gentle film evaporation.
            let target_delta = (2.0 + 0.08 * q_in_w.max(0.0)).clamp(0.0, 12.0);
            let target = (self.temp_k + target_delta).min(max_t);
            let alpha = 1.0 - (-dt_s / 480.0).exp();
            self.surface_film_temp_k += (target - self.surface_film_temp_k) * alpha;
            self.ullage_temp_k += (self.surface_film_temp_k + 1.5 - self.ullage_temp_k).min(max_t - self.ullage_temp_k) * alpha;

            let d_t = (self.surface_film_temp_k - self.temp_k).max(0.0);
            let q_evap_w = 0.15 * h_cond * area * d_t;
            let m_dot_evap = (q_evap_w / h_fg).min(self.liquid_kg / dt_s.max(1e-3) * 1e-3);
            let dm = (m_dot_evap * dt_s).min(self.liquid_kg * 0.01);
            self.liquid_kg = (self.liquid_kg - dm).max(0.0);
            self.vapor_kg += dm;
            self.evap_cond_rate_kg_s = m_dot_evap;
        }
        self.surface_film_temp_k = self
            .surface_film_temp_k
            .clamp(self.species.t_triple_k(), max_t);
        self.ullage_temp_k = self
            .ullage_temp_k
            .clamp(self.species.t_triple_k(), max_t + 30.0);
        self.recompute_pressure();
        self.last_strat_mix_dp_bar = self.pressure_bar - p_before;
    }

    /// Adiabatic compression/expansion of ullage gas during pressurant inflow or liquid drain.
    pub fn apply_adiabatic_ullage_change(&mut self, v_ullage_before_m3: f64, dm_he_in_kg: f64) {
        let v_after = self.ullage_volume_m3().max(1e-4);
        let v_before = v_ullage_before_m3.max(1e-4);
        if self.ullage_temp_k <= 1.0 {
            self.ullage_temp_k = self.temp_k;
        }
        // Polytropic gamma ~ 1.45 (He/vapor mix)
        let ratio = (v_before / v_after).clamp(0.7, 1.4);
        self.ullage_temp_k *= ratio.powf(0.45);
        if dm_he_in_kg > 0.0 {
            // Warm pressurant inflow slightly warms ullage
            let he_tot = (self.ullage_he_kg + self.vapor_kg).max(1e-3);
            let frac = (dm_he_in_kg / he_tot).clamp(0.0, 0.2);
            self.ullage_temp_k += (240.0 - self.ullage_temp_k) * frac * 0.35;
        }
        self.ullage_temp_k = self.ullage_temp_k.clamp(self.species.t_triple_k(), 340.0);
    }

    /// Advance two-phase tank thermodynamics, boiloff, and PRV hysteresis venting conservatively.
    /// Stable for both 5 ms (200 Hz) and multi-hour (1000× warp / 28-day soak) steps.
    pub fn step_thermo_and_prv(
        &mut self,
        q_in_w: f64,
        q_cool_w: f64,
        dt_s: f64,
        allow_boiloff: bool,
        allow_prv: bool,
        cg_body_m: [f64; 3],
    ) -> VentStepOutput {
        let mut out = VentStepOutput::default();
        if dt_s <= 0.0 {
            self.recompute_pressure();
            return out;
        }
        let q_net = q_in_w - q_cool_w;
        self.last_q_net_w = q_net;

        if allow_boiloff {
            // Substep internally during huge warp jumps so pressure/saturation remain smooth.
            let n_sub = (dt_s / 30.0).ceil().clamp(1.0, 128.0) as usize;
            let h = dt_s / n_sub as f64;
            let mut total_boil = 0.0;
            let mut total_vent_prop = 0.0;
            let mut total_vent_he = 0.0;
            let mut prv_edge = false;

            for _ in 0..n_sub {
                self.recompute_pressure();
                let t_sat = self.species.t_sat_k(self.pressure_bar);
                let cp = self.species.cp_liq_j_kg_k();
                let m_liq = self.liquid_kg.max(0.0);
                let h_fg = self.species.h_fg_j_kg(self.temp_k);

                if q_net >= 0.0 {
                    let energy_j = q_net * h;
                    if m_liq > 1e-6 {
                        if self.temp_k < t_sat {
                            let c_liq = m_liq * cp;
                            let e_to_sat = c_liq * (t_sat - self.temp_k);
                            if energy_j <= e_to_sat {
                                self.temp_k += energy_j / c_liq.max(1.0);
                            } else {
                                self.temp_k = t_sat;
                                let excess_j = energy_j - e_to_sat;
                                let dm = (excess_j / h_fg).min(m_liq);
                                self.liquid_kg -= dm;
                                self.vapor_kg += dm;
                                total_boil += dm;
                            }
                        } else {
                            // T >= T_sat(P): excess heat vaporizes liquid at Q_net / h_fg.
                            let dm = (energy_j / h_fg).min(m_liq);
                            self.liquid_kg -= dm;
                            self.vapor_kg += dm;
                            total_boil += dm;
                        }
                    } else {
                        // Dry/vapor-only tank sensible heating
                        let c_vap = (self.vapor_kg * 1_100.0 + self.ullage_he_kg * 5_193.0).max(50.0);
                        self.temp_k = (self.temp_k + energy_j / c_vap).min(380.0);
                    }
                } else {
                    // Net cooling (active cryocooler > heat leak): recondense vapor or subcool liquid.
                    let cool_j = (-q_net) * h;
                    if self.vapor_kg > 0.01 && self.temp_k >= t_sat - 0.5 {
                        let dm_cond = (cool_j / h_fg).min((self.vapor_kg - 0.01).max(0.0));
                        self.vapor_kg -= dm_cond;
                        self.liquid_kg += dm_cond;
                        let rem_j = (cool_j - dm_cond * h_fg).max(0.0);
                        if rem_j > 0.0 {
                            let c_liq = (self.liquid_kg * cp).max(50.0);
                            self.temp_k = (self.temp_k - rem_j / c_liq).max(self.species.t_triple_k() + 2.0);
                        }
                    } else {
                        let c_liq = (self.liquid_kg * cp).max(50.0);
                        self.temp_k = (self.temp_k - cool_j / c_liq).max(self.species.t_triple_k() + 2.0);
                    }
                }

                self.recompute_pressure();

                // PRV hysteresis venting
                if allow_prv {
                    let was_open = self.prv_open;
                    let force_open = self.manual_vent || self.prv_fault_stuck_open;
                    if force_open || self.pressure_bar >= self.prv_crack_bar {
                        self.prv_open = true;
                    } else if self.pressure_bar <= self.prv_reseat_bar {
                        self.prv_open = false;
                    }
                    if self.prv_open && !was_open {
                        prv_edge = true;
                    }

                    if self.prv_open {
                        let m_gas = self.vapor_kg + self.ullage_he_kg;
                        if m_gas > 1e-7 {
                            let target_p = if force_open {
                                0.25
                            } else {
                                self.prv_reseat_bar
                            };
                            let frac_excess = ((self.pressure_bar - target_p) / self.pressure_bar.max(0.05)).clamp(0.0, 0.99);
                            let vent_frac_max = 1.0 - (-0.35 * h).exp(); // stable relaxation
                            let vent_frac = if force_open {
                                (1.0 - (-0.08 * h).exp()).min(0.95)
                            } else {
                                frac_excess.min(vent_frac_max)
                            };
                            let dm_prop_v = (self.vapor_kg * vent_frac).min(self.vapor_kg);
                            let dm_he_v = (self.ullage_he_kg * vent_frac).min(self.ullage_he_kg);
                            self.vapor_kg = (self.vapor_kg - dm_prop_v).max(0.0);
                            self.ullage_he_kg = (self.ullage_he_kg - dm_he_v).max(0.0);
                            total_vent_prop += dm_prop_v;
                            total_vent_he += dm_he_v;
                            self.recompute_pressure();
                            if !force_open && self.pressure_bar <= self.prv_reseat_bar + 1e-4 {
                                self.prv_open = false;
                            }
                        } else {
                            self.prv_open = false;
                        }
                    }
                } else {
                    self.prv_open = false;
                }
            }

            self.boiloff_rate_kg_s = total_boil / dt_s;
            self.vent_rate_kg_s = (total_vent_prop + total_vent_he) / dt_s;
            self.cumulative_boiloff_kg += total_boil;
            self.cumulative_vented_kg += total_vent_prop + total_vent_he;
            out.vented_kg = total_vent_prop;
            out.vented_he_kg = total_vent_he;
            out.prv_opened_edge = prv_edge;

            // Parasitic reaction force & torque from vented vapor (v_eff ~ 320 m/s cold vapor).
            if self.vent_rate_kg_s > 1e-8 {
                let f_mag = self.vent_rate_kg_s * 320.0;
                // Thrust is opposite vent exhaust direction.
                let f = [
                    -self.vent_dir_body[0] * f_mag,
                    -self.vent_dir_body[1] * f_mag,
                    -self.vent_dir_body[2] * f_mag,
                ];
                let r = [
                    self.pos_body_m[0] - cg_body_m[0],
                    self.pos_body_m[1] - cg_body_m[1],
                    self.pos_body_m[2] - cg_body_m[2],
                ];
                out.force_body_n = f;
                out.torque_body_nm = [
                    r[1] * f[2] - r[2] * f[1],
                    r[2] * f[0] - r[0] * f[2],
                    r[0] * f[1] - r[1] * f[0],
                ];
            }
        } else {
            self.boiloff_rate_kg_s = 0.0;
            self.vent_rate_kg_s = 0.0;
            self.prv_open = false;
            self.recompute_pressure();
        }
        out
    }
}

/// High-pressure COPV helium pressurization feeding both cryo tank ullages via regulator.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PressurizationSystem {
    pub copv_he_kg: f64,
    pub copv_volume_m3: f64,
    pub copv_temp_k: f64,
    pub copv_pressure_bar: f64,
    pub regulator_target_bar: f64,
    pub min_feed_bar: f64,
    pub regulator_valve: Valve,
    /// Hook for future autogenous pressurization vehicles (e.g. Starship HLS / Blue Moon).
    pub autogenous_enabled: bool,
    pub pos_body_m: [f64; 3],
    #[serde(default)]
    pub copv_pressure_cycles: u32,
    #[serde(default = "default_copv_max_cycles")]
    pub copv_max_cycles: u32,
    #[serde(default = "default_copv_burst_bar")]
    pub copv_burst_pressure_bar: f64,
}

fn default_copv_max_cycles() -> u32 { 250 }
fn default_copv_burst_bar() -> f64 { 620.0 }

impl PressurizationSystem {
    pub fn from_spec(spec: &VehicleSpec) -> Self {
        let mut p = Self {
            copv_he_kg: spec.copv_he_initial_kg,
            copv_volume_m3: spec.copv_volume_m3,
            copv_temp_k: 280.0,
            copv_pressure_bar: 270.0,
            regulator_target_bar: 3.20,
            min_feed_bar: 1.80,
            regulator_valve: Valve::open("he_reg_main"),
            autogenous_enabled: false,
            pos_body_m: spec.copv_pos_body_m,
            copv_pressure_cycles: 1,
            copv_max_cycles: default_copv_max_cycles(),
            copv_burst_pressure_bar: default_copv_burst_bar(),
        };
        p.recompute_copv_pressure();
        p
    }

    /// Current COPV burst safety factor (burst_pressure / current_pressure). Nominal >= 2.0.
    pub fn copv_safety_factor(&self) -> f64 {
        let eff_burst = self.copv_burst_pressure_bar * (1.0 - 0.18 * self.copv_fatigue_frac());
        eff_burst / self.copv_pressure_bar.max(1.0)
    }

    /// Cumulative COPV pressure-cycle fatigue fraction [0, 1].
    pub fn copv_fatigue_frac(&self) -> f64 {
        (self.copv_pressure_cycles as f64 / self.copv_max_cycles.max(1) as f64).clamp(0.0, 1.0)
    }

    pub fn recompute_copv_pressure(&mut self) {
        let n = self.copv_he_kg.max(0.0) / M_HE_KG_MOL;
        self.copv_pressure_bar =
            ((n * R_UNIVERSAL * self.copv_temp_k.max(50.0)) / self.copv_volume_m3.max(1e-3)
                / PA_PER_BAR)
                .clamp(0.0, 450.0);
    }

    /// Pressurize tank ullage from COPV He when below `regulator_target_bar`.
    /// Strictly conserves total helium mass (`copv_he_kg + tank.ullage_he_kg`).
    pub fn regulate_tank(&mut self, tank: &mut CryoTank, dt_s: f64, enabled: bool) -> f64 {
        self.recompute_copv_pressure();
        if !enabled || !self.regulator_valve.is_passing() || self.copv_he_kg <= 1e-6 || dt_s <= 0.0
        {
            return 0.0;
        }
        tank.recompute_pressure();
        let deficit_bar = self.regulator_target_bar - tank.pressure_bar;
        if deficit_bar <= 0.005 || self.copv_pressure_bar <= tank.pressure_bar + 0.1 {
            return 0.0;
        }
        let v_u = tank.ullage_volume_m3();
        let t_gas = tank.temp_k.max(tank.species.t_triple_k());
        let dn_needed = (deficit_bar * PA_PER_BAR * v_u) / (R_UNIVERSAL * t_gas);
        let dm_needed = dn_needed * M_HE_KG_MOL;
        // Max transfer rate capped smoothly at 0.08 kg/s across regulator orifice.
        let dm = dm_needed
            .min(0.08 * dt_s)
            .min(self.copv_he_kg);
        if dm > 0.0 {
            self.copv_he_kg -= dm;
            tank.ullage_he_kg += dm;
            self.recompute_copv_pressure();
            tank.recompute_pressure();
        }
        dm
    }
}

/// Housner/Dodge spring-mass-pendulum propellant slosh oscillator (Phase 13 Stage 4).
///
/// Integrates lateral slosh displacement `x_s, y_s` and emits reactive forces/torques
/// plus an ullage-splash condensation pressure-drop request for NPSH coupling.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct PropellantSloshState {
    pub disp_m: [f64; 2],
    pub vel_m_s: [f64; 2],
    pub torque_body_nm: [f64; 3],
    #[serde(default)]
    pub force_body_n: [f64; 3],
    pub energy_frac: f64,
    /// Last Housner ω₁ (rad/s) and ζ₁ used this step (HUD / tests).
    #[serde(default)]
    pub omega_1_rad_s: f64,
    #[serde(default)]
    pub zeta_1: f64,
    #[serde(default)]
    pub m1_kg: f64,
    /// Requested ullage ΔP collapse (bar) from cold-liquid splash into warm vapor.
    #[serde(default)]
    pub ullage_collapse_dp_bar: f64,
}

impl PropellantSloshState {
    #[allow(clippy::too_many_arguments)]
    pub fn step(
        &mut self,
        dt_s: f64,
        fill_frac: f64,
        liq_mass_kg: f64,
        axial_accel_m_s2: f64,
        omega_body: [f64; 3],
        alpha_body: [f64; 3],
        tank_z_rel_m: f64,
    ) {
        // Legacy signature retained; Housner params derived internally from fill + a_eff.
        self.step_housner(
            dt_s,
            fill_frac,
            liq_mass_kg,
            [0.0, 0.0, axial_accel_m_s2],
            omega_body,
            alpha_body,
            tank_z_rel_m,
            0.285, // default tank radius (m) — overridden when mass_properties supplies one
            0.12,  // default baffle ζ
            0.05,  // Bond critical a
            0.22,  // x_max
        );
    }

    /// Full Housner/Dodge step with explicit tank radius / baffle damping / Bond transition.
    #[allow(clippy::too_many_arguments)]
    pub fn step_housner(
        &mut self,
        dt_s: f64,
        fill_frac: f64,
        liq_mass_kg: f64,
        a_eff_body: [f64; 3],
        omega_body: [f64; 3],
        alpha_body: [f64; 3],
        tank_z_rel_m: f64,
        tank_radius_m: f64,
        zeta_baffle: f64,
        a_bond_crit: f64,
        x_max_m: f64,
    ) {
        self.ullage_collapse_dp_bar = 0.0;
        if dt_s <= 0.0 || liq_mass_kg < 1.0 {
            self.disp_m = [0.0; 2];
            self.vel_m_s = [0.0; 2];
            self.torque_body_nm = [0.0; 3];
            self.force_body_n = [0.0; 3];
            self.energy_frac = 0.0;
            self.omega_1_rad_s = 0.0;
            self.m1_kg = 0.0;
            return;
        }
        if dt_s > 0.5 {
            let damp = (-dt_s / 6.0).exp();
            self.disp_m[0] *= damp;
            self.disp_m[1] *= damp;
            self.vel_m_s[0] *= damp;
            self.vel_m_s[1] *= damp;
            self.torque_body_nm = [0.0; 3];
            self.force_body_n = [0.0; 3];
            self.energy_frac =
                ((self.disp_m[0].hypot(self.disp_m[1])) / x_max_m.max(0.05)).clamp(0.0, 1.0);
            return;
        }
        let f = fill_frac.clamp(0.0, 1.0);
        let r = tank_radius_m.max(1e-3);
        let h_r = (2.0 * f).clamp(0.05, 8.0); // proxy h/R from fill fraction
        let m1_frac = (0.46 * (1.84 * h_r).tanh() / h_r.max(0.2)).clamp(0.02, 0.55);
        let m_slosh = liq_mass_kg * m1_frac * (4.0 * f * (1.0 - f)).clamp(0.15, 1.0);
        let a_eff = (a_eff_body[0].powi(2) + a_eff_body[1].powi(2) + a_eff_body[2].powi(2))
            .sqrt()
            .max(1e-4);
        let low_g = a_eff < a_bond_crit;
        let omega_n = if low_g {
            (0.08 / r).sqrt()
        } else {
            ((1.84 * a_eff / r) * (1.84 * h_r).tanh()).sqrt()
        };
        let zeta = if low_g {
            (zeta_baffle * 0.35 + 0.25).clamp(0.05, 0.6)
        } else {
            zeta_baffle.clamp(0.02, 0.4)
        };
        self.omega_1_rad_s = omega_n;
        self.zeta_1 = zeta;
        self.m1_kg = m_slosh;
        let k_s = omega_n * omega_n;
        let c_s = 2.0 * zeta * omega_n;

        let force_x = (-alpha_body[1] * tank_z_rel_m
            + omega_body[0] * omega_body[2] * tank_z_rel_m * 0.25
            - a_eff_body[0])
            .clamp(-4.0, 4.0);
        let force_y = (alpha_body[0] * tank_z_rel_m
            + omega_body[1] * omega_body[2] * tank_z_rel_m * 0.25
            - a_eff_body[1])
            .clamp(-4.0, 4.0);

        let a_x = force_x - k_s * self.disp_m[0] - c_s * self.vel_m_s[0];
        let a_y = force_y - k_s * self.disp_m[1] - c_s * self.vel_m_s[1];

        self.vel_m_s[0] = (self.vel_m_s[0] + a_x * dt_s).clamp(-1.5, 1.5);
        self.vel_m_s[1] = (self.vel_m_s[1] + a_y * dt_s).clamp(-1.5, 1.5);
        let xm = x_max_m.max(0.05);
        self.disp_m[0] = (self.disp_m[0] + self.vel_m_s[0] * dt_s).clamp(-xm, xm);
        self.disp_m[1] = (self.disp_m[1] + self.vel_m_s[1] * dt_s).clamp(-xm, xm);

        // Reactive force on bus: F = −m1 (k x + c v)  (spring-damper restoring)
        let fx = -m_slosh * (k_s * self.disp_m[0] + c_s * self.vel_m_s[0]);
        let fy = -m_slosh * (k_s * self.disp_m[1] + c_s * self.vel_m_s[1]);
        self.force_body_n = [fx.clamp(-800.0, 800.0), fy.clamp(-800.0, 800.0), 0.0];
        let tau_x = (fy * tank_z_rel_m).clamp(-40.0, 40.0);
        let tau_y = (-fx * tank_z_rel_m).clamp(-40.0, 40.0);
        self.torque_body_nm = [tau_x, tau_y, 0.0];
        self.energy_frac = (self.disp_m[0].hypot(self.disp_m[1]) / xm).clamp(0.0, 1.0);

        // Cold-liquid splash → warm ullage condensation collapse ΔP (bar), scales with |v_s| · m1
        let splash = self.vel_m_s[0].hypot(self.vel_m_s[1]) * (m_slosh / liq_mass_kg.max(1.0));
        if splash > 0.08 && f > 0.15 && f < 0.92 {
            self.ullage_collapse_dp_bar = (splash * 0.35).clamp(0.0, 1.2);
        }
    }
}

/// Generic tank supporting non-methalox resources (`Hydrazine`, `Lh2`, `Xenon`, etc.).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct GenericTank {
    pub id: String,
    pub hardpoint_id: String,
    pub resource: ResourceId,
    pub role: String,
    pub liquid_kg: f64,
    pub vapor_kg: f64,
    pub ullage_he_kg: f64,
    pub residual_trapped_kg: f64,
    pub volume_m3: f64,
    pub temp_k: f64,
    pub pressure_bar: f64,
    pub pos_body_m: [f64; 3],
    pub prv_crack_bar: f64,
    pub prv_reseat_bar: f64,
    pub prv_open: bool,
    pub boiloff_rate_kg_s: f64,
    pub cumulative_boiloff_kg: f64,
}

impl GenericTank {
    pub fn total_mass_kg(&self) -> f64 {
        self.liquid_kg.max(0.0) + self.vapor_kg.max(0.0) + self.ullage_he_kg.max(0.0)
    }

    pub fn usable_liquid_kg(&self, enforce_residuals: bool) -> f64 {
        if enforce_residuals {
            (self.liquid_kg - self.residual_trapped_kg).max(0.0)
        } else {
            self.liquid_kg.max(0.0)
        }
    }

    pub fn step_boiloff(&mut self, q_in_w: f64, q_cool_w: f64, dt_s: f64, allow_boiloff: bool) {
        if !allow_boiloff || dt_s <= 0.0 || self.resource != ResourceId::Lh2 {
            self.boiloff_rate_kg_s = 0.0;
            return;
        }
        let q_net = q_in_w - q_cool_w;
        if q_net <= 0.0 || self.liquid_kg <= 1e-6 {
            self.boiloff_rate_kg_s = 0.0;
            return;
        }
        let h_fg = CryoSpecies::Lh2.h_fg_j_kg(self.temp_k);
        let dm = (q_net * dt_s / h_fg).min(self.liquid_kg);
        self.liquid_kg -= dm;
        self.vapor_kg += dm;
        self.boiloff_rate_kg_s = dm / dt_s;
        self.cumulative_boiloff_kg += dm;
        let v_liq = self.liquid_kg / CryoSpecies::Lh2.rho_liq_kg_m3();
        let v_u = (self.volume_m3 - v_liq).max(0.02 * self.volume_m3);
        let n_vap = self.vapor_kg / CryoSpecies::Lh2.molar_mass_kg_mol();
        self.pressure_bar = ((n_vap * R_UNIVERSAL * self.temp_k.max(15.0) / v_u) / PA_PER_BAR)
            .clamp(0.1, 40.0);
        if self.pressure_bar >= self.prv_crack_bar {
            self.prv_open = true;
        } else if self.pressure_bar <= self.prv_reseat_bar {
            self.prv_open = false;
        }
        if self.prv_open && self.vapor_kg > 1e-5 {
            let frac = ((self.pressure_bar - self.prv_reseat_bar) / self.pressure_bar.max(0.1))
                .clamp(0.0, 0.5);
            self.vapor_kg = (self.vapor_kg * (1.0 - frac)).max(0.0);
        }
    }
}

/// Real craft-configured RCS propellant species with thermodynamic & compressibility properties.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum RcsPropellantKind {
    #[default]
    ColdGasHe,
    ColdGasN2,
    MonopropN2h4,
    MonopropHtp,
    BipropGoxGch4,
    BipropMmhNto,
}

impl RcsPropellantKind {
    pub fn from_tag(s: &str) -> Self {
        match s.trim().to_ascii_lowercase().as_str() {
            "gn2" | "n2" | "cold_gas_n2" => RcsPropellantKind::ColdGasN2,
            "n2h4" | "hydrazine" | "monoprop_n2h4" => RcsPropellantKind::MonopropN2h4,
            "htp" | "h2o2" | "monoprop_htp" => RcsPropellantKind::MonopropHtp,
            "gox/gch4" | "gox_gch4" | "methalox_rcs" => RcsPropellantKind::BipropGoxGch4,
            "mmh/nto" | "mmh_nto" => RcsPropellantKind::BipropMmhNto,
            _ => RcsPropellantKind::ColdGasHe,
        }
    }

    pub const fn label(self) -> &'static str {
        match self {
            RcsPropellantKind::ColdGasHe => "GHe",
            RcsPropellantKind::ColdGasN2 => "GN2",
            RcsPropellantKind::MonopropN2h4 => "N2H4",
            RcsPropellantKind::MonopropHtp => "HTP",
            RcsPropellantKind::BipropGoxGch4 => "GOX/GCH4",
            RcsPropellantKind::BipropMmhNto => "MMH/NTO",
        }
    }

    pub const fn resource_id(self) -> ResourceId {
        match self {
            RcsPropellantKind::ColdGasHe => ResourceId::GHe,
            RcsPropellantKind::ColdGasN2 => ResourceId::GN2,
            RcsPropellantKind::MonopropN2h4 => ResourceId::Hydrazine,
            RcsPropellantKind::MonopropHtp => ResourceId::Htp,
            RcsPropellantKind::BipropGoxGch4 => ResourceId::Gch4,
            RcsPropellantKind::BipropMmhNto => ResourceId::Mmh,
        }
    }

    pub const fn is_cold_gas(self) -> bool {
        matches!(self, RcsPropellantKind::ColdGasHe | RcsPropellantKind::ColdGasN2)
    }

    pub const fn molar_mass_kg_mol(self) -> f64 {
        match self {
            RcsPropellantKind::ColdGasHe => 0.004_002_6,
            RcsPropellantKind::ColdGasN2 => 0.028_013_4,
            RcsPropellantKind::MonopropN2h4 => 0.032_045,
            RcsPropellantKind::MonopropHtp => 0.034_015,
            RcsPropellantKind::BipropGoxGch4 => 0.020_6,
            RcsPropellantKind::BipropMmhNto => 0.021_8,
        }
    }

    pub const fn gamma(self) -> f64 {
        match self {
            RcsPropellantKind::ColdGasHe => 1.667,
            RcsPropellantKind::ColdGasN2 => 1.400,
            RcsPropellantKind::MonopropN2h4 => 1.298,
            RcsPropellantKind::MonopropHtp => 1.270,
            RcsPropellantKind::BipropGoxGch4 => 1.160,
            RcsPropellantKind::BipropMmhNto => 1.182,
        }
    }

    pub const fn r_specific_j_kg_k(self) -> f64 {
        R_UNIVERSAL / self.molar_mass_kg_mol()
    }

    /// Peng-Robinson cubic real-gas compressibility `Z(P, T)` for cold-gas `GHe` / `GN2` tanks.
    ///
    /// Uses NIST critical constants `(T_c, P_c, ω)` and solves the cubic EoS
    /// `Z³ - (1 - B) Z² + (A - 3B² - 2B) Z - (AB - B² - B³) = 0` analytically (selecting
    /// the physically valid vapor/supercritical or compressed-liquid root with a liquid-packing
    /// density guard so `GN2` at `280 bar / 90 K` stays physically bounded ~780-815 kg/m³).
    pub fn compressibility_z(self, p_bar: f64, t_k: f64) -> f64 {
        if !self.is_cold_gas() {
            return 1.0;
        }
        let p_pa = p_bar.max(0.0) * PA_PER_BAR;
        if p_pa < 1.0 {
            return 1.0;
        }
        let t = t_k.max(25.0);
        // NIST critical parameters: (T_c [K], P_c [Pa], acentric factor ω, max dense-phase ρ [kg/m³])
        let (tc, pc, omega, max_rho) = match self {
            RcsPropellantKind::ColdGasHe => (5.1953, 2.2746e5, -0.390, 150.0),
            RcsPropellantKind::ColdGasN2 => (126.192, 33.958e5, 0.0372, 815.0),
            _ => return 1.0,
        };
        let tr = (t / tc).max(0.15);
        let kappa = 0.37464 + 1.54226 * omega - 0.26992 * omega * omega;
        let alpha = (1.0 + kappa * (1.0 - tr.sqrt())).powi(2);
        let a_pr = 0.457235529 * (R_UNIVERSAL * tc).powi(2) / pc * alpha;
        let b_pr = 0.077796074 * R_UNIVERSAL * tc / pc;

        let rt = R_UNIVERSAL * t;
        let a_dim = a_pr * p_pa / (rt * rt);
        let b_dim = b_pr * p_pa / rt;

        // Solve Z^3 + c2 Z^2 + c1 Z + c0 = 0
        let c2 = -(1.0 - b_dim);
        let c1 = a_dim - 3.0 * b_dim * b_dim - 2.0 * b_dim;
        let c0 = -(a_dim * b_dim - b_dim * b_dim - b_dim * b_dim * b_dim);

        let p_dep = c1 - c2 * c2 / 3.0;
        let q_dep = 2.0 * c2 * c2 * c2 / 27.0 - c2 * c1 / 3.0 + c0;
        let disc = 0.25 * q_dep * q_dep + (p_dep / 3.0).powi(3);

        let mut z = if disc >= 0.0 {
            let s = disc.sqrt();
            let u = (-0.5 * q_dep + s).cbrt();
            let v = (-0.5 * q_dep - s).cbrt();
            u + v - c2 / 3.0
        } else {
            let r_c = (-p_dep / 3.0).max(1e-18).sqrt();
            let cos_arg = (-0.5 * q_dep / (r_c * r_c * r_c)).clamp(-1.0, 1.0);
            let phi = cos_arg.acos();
            let mut roots = [
                2.0 * r_c * (phi / 3.0).cos() - c2 / 3.0,
                2.0 * r_c * ((phi + std::f64::consts::TAU) / 3.0).cos() - c2 / 3.0,
                2.0 * r_c * ((phi + 2.0 * std::f64::consts::TAU) / 3.0).cos() - c2 / 3.0,
            ];
            roots.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            // Below Tc at high P, compressed liquid is the smallest root > b_dim; above Tc or low P, largest root.
            if t < tc && p_pa > 0.5 * pc {
                roots.iter().copied().find(|&r| r > b_dim * 1.02).unwrap_or(roots[2])
            } else {
                roots[2]
            }
        };

        // Ensure physical hard-sphere covolume bound & dense-phase liquid density ceiling
        // (prevents unphysical density spikes like 1,400 kg/m³ for GN2 at 280 bar / 90 K).
        let z_covol = (b_dim * 1.04).max(0.05);
        let z_rho_min = p_pa / (max_rho * self.r_specific_j_kg_k() * t);
        z = z.max(z_covol).max(z_rho_min);
        if !z.is_finite() {
            1.0
        } else {
            z
        }
    }

    /// Approximate Joule-Thomson cooling/warming coefficient (K/bar across regulator).
    pub const fn joule_thomson_k_per_bar(self) -> f64 {
        match self {
            // Helium actually slightly warms upon throttling at 280 K (-0.06 K/bar), while tank expands adiabatically & cools!
            RcsPropellantKind::ColdGasHe => -0.055,
            RcsPropellantKind::ColdGasN2 => 0.22,
            _ => 0.0,
        }
    }

    pub const fn mixture_id(self) -> &'static str {
        match self {
            RcsPropellantKind::ColdGasHe => "ghe_cold_gas",
            RcsPropellantKind::ColdGasN2 => "gn2_cold_gas",
            RcsPropellantKind::MonopropN2h4 => "n2h4",
            RcsPropellantKind::MonopropHtp => "n2h4",
            RcsPropellantKind::BipropGoxGch4 => "lox_lch4",
            RcsPropellantKind::BipropMmhNto => "mmh_nto",
        }
    }
}


/// Explicit multi-stage engine ignition state machine (Phase 9).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum IgnitionState {
    #[default]
    Off,
    Purge,
    Chilldown,
    IgniterFire,
    IgnitionDelay,
    LStarRamp,
    Running,
    ShutdownPurge,
    Cooldown,
}

impl IgnitionState {
    pub const fn label(self) -> &'static str {
        match self {
            Self::Off => "OFF",
            Self::Purge => "PURGE",
            Self::Chilldown => "CHILLDOWN",
            Self::IgniterFire => "IGNITER_FIRE",
            Self::IgnitionDelay => "IGNITION_DELAY",
            Self::LStarRamp => "L_STAR_RAMP",
            Self::Running => "RUNNING",
            Self::ShutdownPurge => "SHUTDOWN_PURGE",
            Self::Cooldown => "COOLDOWN",
        }
    }
}

/// Primary failure cause recorded on the latest ignition attempt or burn interruption.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum IgnitionFailureCause {
    #[default]
    None,
    UllageVapor,
    WarmFeedline,
    NoIgniters,
    HeLow,
    ThermalLockout,
    BusBlackout,
    HardStart,
}

impl IgnitionFailureCause {
    pub const fn label(self) -> &'static str {
        match self {
            Self::None => "NONE",
            Self::UllageVapor => "ULLAGE VAPOR",
            Self::WarmFeedline => "WARM FEEDLINE",
            Self::NoIgniters => "NO IGNITERS",
            Self::HeLow => "HE LOW",
            Self::ThermalLockout => "THERMAL LOCK",
            Self::BusBlackout => "BUS BLACKOUT",
            Self::HardStart => "HARD START",
        }
    }
}

fn splitmix64_unit(mut x: u64) -> f64 {
    x = x.wrapping_add(0x9E37_79B9_7F4A_7C15);
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^= x >> 31;
    (x >> 11) as f64 / ((1_u64 << 53) as f64)
}

fn default_ign_delay_s() -> f64 { 0.12 }
fn default_min_ullage() -> f64 { 0.55 }
fn default_chill_req_k() -> f64 { 145.0 }
fn default_hard_start() -> f64 { 0.15 }
fn default_restart_cd() -> f64 { 1.2 }

/// Complete propulsion, cryogenic conditioning, ullage, chilldown, CEA combustion, and RCS manifold state.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PropulsionSystem {
    pub lox: CryoTank,
    pub lch4: CryoTank,
    pub pressurization: PressurizationSystem,
    pub rcs_prop_kg: f64,
    pub rcs_tank_volume_m3: f64,
    pub rcs_pos_body_m: [f64; 3],
    pub rcs_isp_s: f64,
    #[serde(default)]
    pub rcs_species: RcsPropellantKind,
    #[serde(default = "default_rcs_temp_k")]
    pub rcs_tank_temp_k: f64,
    #[serde(default = "default_rcs_p_bar")]
    pub rcs_tank_pressure_bar: f64,
    #[serde(default = "default_one_f64")]
    pub rcs_compressibility_z: f64,
    #[serde(default = "default_rcs_reg_bar")]
    pub rcs_regulator_bar: f64,
    #[serde(default = "default_rcs_isp_s")]
    pub rcs_live_isp_s: f64,
    #[serde(default = "default_one_f64")]
    pub rcs_thrust_scale: f64,
    #[serde(default = "default_rcs_eps")]
    pub rcs_nozzle_eps: f64,
    pub rcs_quad_valves: [Valve; 4],
    /// Separate stuck-open thruster solenoid flag so closing the upstream quad latch valve isolates it.
    pub rcs_quad_stuck_open: [bool; 4],
    pub nominal_of_ratio: f64,
    pub live_of_ratio: f64,
    pub ullage_settled: f64,
    pub settling_pulse_timer_s: f64,
    pub feedline_temp_k: f64,
    pub feedline_chilled_threshold_k: f64,
    pub chilldown_active: bool,
    pub igniters_remaining: u32,
    pub igniters_max: u32,
    pub engine_was_lit: bool,
    pub main_max_thrust_n: f64,
    pub main_isp_s: f64,
    pub thrust_derate_factor: f64,
    pub cavitation_warning: bool,
    pub thermal_lockout: bool,
    pub cryocooler_equipped: bool,
    pub cryocooler_enabled: bool,
    pub cryocooler_cooling_w: f64,
    pub cryocooler_power_w: f64,
    pub last_burn_reason: String,
    pub last_main_mdot_kg_s: f64,
    pub last_rcs_mdot_kg_s: f64,
    #[serde(default = "default_throttle_min")]
    pub throttle_min: f64,
    #[serde(default)]
    pub slosh: PropellantSloshState,
    #[serde(default)]
    pub extra_tanks: Vec<GenericTank>,
    #[serde(default)]
    pub rcs_quad_indices: Vec<u8>,
    #[serde(default)]
    pub thruster_pulses: Vec<u64>,
    #[serde(default)]
    pub thruster_test_fire_timer_s: Vec<f64>,
    #[serde(default = "default_true_prop")]
    pub main_feed_open: bool,
    #[serde(default)]
    pub main_feed_drop_bar: f64,
    #[serde(default = "default_mixture_str")]
    pub mixture_id: String,
    #[serde(default)]
    pub equilibrium_mode: crate::systems::combustion_db::EquilibriumMode,
    #[serde(default = "default_eps_80")]
    pub nozzle_expansion_ratio: f64,
    #[serde(default)]
    pub chamber_pressure_bar: f64,
    #[serde(default = "default_pc_45")]
    pub nominal_pc_bar: f64,
    #[serde(default = "default_lstar_s")]
    pub chamber_l_star_tau_s: f64,
    #[serde(default)]
    pub last_combustion: crate::systems::combustion_db::CombustionEval,
    #[serde(default = "default_one_f64")]
    pub ox_valve_throttle: f64,
    #[serde(default = "default_one_f64")]
    pub fuel_valve_throttle: f64,
    #[serde(default)]
    pub ox_rich_warning: bool,
    #[serde(default)]
    pub fuel_rich_soot_warning: bool,
    #[serde(default)]
    pub igniter_type: crate::craft::IgniterType,
    #[serde(default)]
    pub ignition_state: IgnitionState,
    #[serde(default)]
    pub ignition_stage_t_s: f64,
    #[serde(default = "default_ign_delay_s")]
    pub ignition_delay_s: f64,
    #[serde(default = "default_min_ullage")]
    pub min_ullage_settled: f64,
    #[serde(default = "default_chill_req_k")]
    pub chilldown_req_k: f64,
    #[serde(default = "default_hard_start")]
    pub hard_start_risk: f64,
    #[serde(default = "default_restart_cd")]
    pub restart_cooldown_s: f64,
    #[serde(default)]
    pub ignition_attempts: u64,
    #[serde(default)]
    pub ignition_failure_cause: IgnitionFailureCause,
    #[serde(default)]
    pub hard_start_events: u32,
    #[serde(default)]
    pub ignition_sputter_timer_s: f64,
    #[serde(default)]
    pub effective_ignition_delay_s: f64,
}

fn default_rcs_temp_k() -> f64 { 280.0 }
fn default_rcs_p_bar() -> f64 { 290.0 }
fn default_one_f64() -> f64 { 1.0 }
fn default_rcs_reg_bar() -> f64 { 12.0 }
fn default_rcs_isp_s() -> f64 { 165.0 }
fn default_rcs_eps() -> f64 { 50.0 }
fn default_mixture_str() -> String { "lox_lch4".to_owned() }
fn default_eps_80() -> f64 { 80.0 }
fn default_pc_45() -> f64 { 45.0 }
fn default_lstar_s() -> f64 { 0.035 }

fn default_throttle_min() -> f64 {
    crate::constants::VR900_THROTTLE_MIN
}
fn default_true_prop() -> bool {
    true
}

#[derive(Clone, Copy, Debug)]
pub struct MainBurnResult {
    pub actual_throttle: f64,
    pub thrust_scale: f64,
    pub mdot_lox_kg_s: f64,
    pub mdot_lch4_kg_s: f64,
    pub ignition_event: bool,
    pub flameout: bool,
    pub cavitation: bool,
    pub thermal_lockout: bool,
}

impl PropulsionSystem {
    pub fn from_spec(spec: &VehicleSpec, start_chilled: bool, start_settled: bool) -> Self {
        let lox_tot = spec.initial_lox_total_kg();
        let lch4_tot = spec.initial_lch4_total_kg();
        let lox = CryoTank::new(
            "lox_main",
            CryoSpecies::Lox,
            lox_tot,
            spec.lox_initial_vapor_kg,
            spec.lox_ullage_he_initial_kg,
            lox_tot * spec.residual_fraction,
            spec.lox_volume_m3,
            92.0,
            spec.lox_tank_pos_body_m,
            [1.0, 0.0, 0.0],
        );
        let lch4 = CryoTank::new(
            "lch4_main",
            CryoSpecies::Lch4,
            lch4_tot,
            spec.lch4_initial_vapor_kg,
            spec.lch4_ullage_he_initial_kg,
            lch4_tot * spec.residual_fraction,
            spec.lch4_volume_m3,
            113.0,
            spec.lch4_tank_pos_body_m,
            [-1.0, 0.0, 0.0],
        );
        let mut p = Self {
            lox,
            lch4,
            pressurization: PressurizationSystem::from_spec(spec),
            rcs_prop_kg: spec.rcs_prop_initial_kg,
            rcs_tank_volume_m3: spec.rcs_tank_volume_m3,
            rcs_pos_body_m: spec.rcs_pos_body_m,
            rcs_isp_s: spec.rcs_isp_s,
            rcs_species: RcsPropellantKind::ColdGasHe,
            rcs_tank_temp_k: 280.0,
            rcs_tank_pressure_bar: 290.0,
            rcs_compressibility_z: 1.0,
            rcs_regulator_bar: 12.0,
            rcs_live_isp_s: spec.rcs_isp_s,
            rcs_thrust_scale: 1.0,
            rcs_nozzle_eps: 50.0,
            rcs_quad_valves: [
                Valve::open("rcs_q0"),
                Valve::open("rcs_q1"),
                Valve::open("rcs_q2"),
                Valve::open("rcs_q3"),
            ],
            rcs_quad_stuck_open: [false; 4],
            nominal_of_ratio: spec.nominal_of_ratio,
            live_of_ratio: spec.nominal_of_ratio,
            ullage_settled: if start_settled { 1.0 } else { 0.25 },
            settling_pulse_timer_s: 0.0,
            feedline_temp_k: if start_chilled { 112.0 } else { 225.0 },
            feedline_chilled_threshold_k: 125.0,
            chilldown_active: false,
            igniters_remaining: spec.igniters_initial,
            igniters_max: spec.igniters_initial,
            engine_was_lit: false,
            main_max_thrust_n: spec.main_max_thrust_n,
            main_isp_s: spec.main_isp_s,
            thrust_derate_factor: 1.0,
            cavitation_warning: false,
            thermal_lockout: false,
            cryocooler_equipped: spec.cryocooler_equipped,
            cryocooler_enabled: spec.cryocooler_equipped,
            cryocooler_cooling_w: spec.cryocooler_cooling_w,
            cryocooler_power_w: spec.cryocooler_power_w,
            last_burn_reason: "READY".to_owned(),
            last_main_mdot_kg_s: 0.0,
            last_rcs_mdot_kg_s: 0.0,
            throttle_min: crate::constants::VR900_THROTTLE_MIN,
            slosh: PropellantSloshState::default(),
            extra_tanks: Vec::new(),
            rcs_quad_indices: Vec::new(),
            thruster_pulses: vec![0; 16],
            thruster_test_fire_timer_s: vec![0.0; 16],
            main_feed_open: true,
            main_feed_drop_bar: 0.0,
            mixture_id: "lox_lch4".to_owned(),
            equilibrium_mode: crate::systems::combustion_db::EquilibriumMode::Shifting,
            nozzle_expansion_ratio: 80.0,
            chamber_pressure_bar: 0.0,
            nominal_pc_bar: 45.0,
            chamber_l_star_tau_s: 0.035,
            last_combustion: crate::systems::combustion_db::CombustionEval::default(),
            ox_valve_throttle: 1.0,
            fuel_valve_throttle: 1.0,
            ox_rich_warning: false,
            fuel_rich_soot_warning: false,
            igniter_type: crate::craft::IgniterType::Spark,
            ignition_state: IgnitionState::Off,
            ignition_stage_t_s: 0.0,
            ignition_delay_s: 0.12,
            min_ullage_settled: 0.55,
            chilldown_req_k: 145.0,
            hard_start_risk: 0.15,
            restart_cooldown_s: 1.2,
            ignition_attempts: 0,
            ignition_failure_cause: IgnitionFailureCause::None,
            hard_start_events: 0,
            ignition_sputter_timer_s: 0.0,
            effective_ignition_delay_s: 0.12,
        };
        p.recompute_rcs_thermo();
        p
    }

    pub fn from_craft(
        pkg: &crate::craft::CraftPackage,
        start_chilled: bool,
        start_settled: bool,
    ) -> Self {
        let spec = pkg.to_vehicle_spec();
        let mut p = Self::from_spec(&spec, start_chilled, start_settled);
        let s = &pkg.systems;
        p.throttle_min = s.engine.throttle_min.clamp(0.05, 1.0);
        p.igniter_type = s.engine.igniter_type;
        p.ignition_delay_s = s.engine.ignition_delay_s.clamp(0.05, 0.50);
        p.min_ullage_settled = s.engine.min_ullage_settled.clamp(0.0, 0.98);
        p.chilldown_req_k = s.engine.chilldown_req_k.clamp(95.0, 320.0);
        p.feedline_chilled_threshold_k = p.chilldown_req_k;
        p.hard_start_risk = s.engine.hard_start_risk.clamp(0.0, 1.0);
        p.restart_cooldown_s = s.engine.restart_cooldown_s.clamp(0.0, 30.0);
        if let Some(ox) = s.tanks.iter().find(|t| t.role == "main_ox") {
            p.lox.id = ox.id.clone();
            p.lox.prv_crack_bar = ox.prv_crack_bar;
            p.lox.prv_reseat_bar = ox.prv_reseat_bar;
            p.lox.vent_dir_body = ox.vent_dir_body;
            p.lox.temp_k = ox.initial_temp_k;
            p.lox.surface_film_temp_k = ox.initial_temp_k;
            p.lox.recompute_pressure();
        } else {
            p.lox.liquid_kg = 0.0;
            p.lox.vapor_kg = 0.0;
            p.lox.ullage_he_kg = 0.0;
            p.lox.residual_trapped_kg = 0.0;
        }
        if let Some(fu) = s.tanks.iter().find(|t| t.role == "main_fuel") {
            p.lch4.id = fu.id.clone();
            p.lch4.prv_crack_bar = fu.prv_crack_bar;
            p.lch4.prv_reseat_bar = fu.prv_reseat_bar;
            p.lch4.vent_dir_body = fu.vent_dir_body;
            p.lch4.temp_k = fu.initial_temp_k;
            p.lch4.surface_film_temp_k = fu.initial_temp_k;
            p.lch4.recompute_pressure();
        } else {
            p.lch4.liquid_kg = 0.0;
            p.lch4.vapor_kg = 0.0;
            p.lch4.ullage_he_kg = 0.0;
            p.lch4.residual_trapped_kg = 0.0;
        }
        p.extra_tanks = s
            .tanks
            .iter()
            .filter(|t| t.role == "aux")
            .map(|t| {
                let pos = pkg
                    .hardpoints
                    .find(&t.hardpoint_id)
                    .map(|h| h.pos_body_m)
                    .unwrap_or([0.0; 3]);
                let liq = (t.initial_mass_kg - t.initial_vapor_kg).max(0.0);
                GenericTank {
                    id: t.id.clone(),
                    hardpoint_id: t.hardpoint_id.clone(),
                    resource: t.resource,
                    role: t.role.clone(),
                    liquid_kg: liq,
                    vapor_kg: t.initial_vapor_kg.max(0.0),
                    ullage_he_kg: t.initial_ullage_he_kg.max(0.0),
                    residual_trapped_kg: t.initial_mass_kg * t.residual_fraction,
                    volume_m3: t.volume_m3.max(0.02),
                    temp_k: t.initial_temp_k,
                    pressure_bar: if t.resource == ResourceId::Lh2 { 2.0 } else { 18.0 },
                    pos_body_m: pos,
                    prv_crack_bar: t.prv_crack_bar,
                    prv_reseat_bar: t.prv_reseat_bar,
                    prv_open: false,
                    boiloff_rate_kg_s: 0.0,
                    cumulative_boiloff_kg: 0.0,
                }
            })
            .collect();
        p.rcs_quad_indices = s.rcs_thrusters.iter().map(|r| r.quad_index.min(3)).collect();
        p.thruster_pulses = vec![0; s.rcs_thrusters.len()];
        p.thruster_test_fire_timer_s = vec![0.0; s.rcs_thrusters.len()];
        p.rcs_species = RcsPropellantKind::from_tag(&s.rcs_propulsion.species);
        p.rcs_regulator_bar = s.rcs_propulsion.regulator_bar.max(1.0);
        p.rcs_nozzle_eps = s.rcs_propulsion.nozzle_expansion_ratio.max(5.0);
        if let Some(rt) = s.tanks.iter().find(|t| t.role == "rcs") {
            p.rcs_tank_temp_k = rt.initial_temp_k.max(50.0);
            p.rcs_tank_volume_m3 = rt.volume_m3.max(0.01);
        }
        p.mixture_id = s.engine.mixture_id.clone();
        p.nozzle_expansion_ratio = s.engine.nozzle_expansion_ratio.max(5.0);
        p.nominal_pc_bar = s.engine.nominal_pc_bar.max(1.0);
        p.chamber_l_star_tau_s = s.engine.chamber_l_star_tau_s.clamp(0.005, 0.25);
        p.last_combustion = crate::systems::combustion_db::CombustionDatabase::global().query(
            &crate::systems::combustion_db::CombustionQuery {
                mixture_id: &p.mixture_id,
                of_ratio: p.nominal_of_ratio,
                pc_bar: p.nominal_pc_bar,
                t_inlet_k: if p.mixture_id == "lox_lch4" { 100.0 } else { 290.0 },
                eps_area: p.nozzle_expansion_ratio,
                p_amb_bar: 0.0,
                mode: p.equilibrium_mode,
            },
        );
        p.recompute_rcs_thermo();
        p
    }

    /// Recompute real cold-gas / monoprop / biprop RCS tank pressure, compressibility Z(P,T),
    /// Joule-Thomson nozzle temperature, live Isp, and regulator blowdown thrust scaling.
    pub fn recompute_rcs_thermo(&mut self) {
        if self.rcs_species.is_cold_gas() {
            let n_mol = self.rcs_prop_kg.max(0.0) / self.rcs_species.molar_mass_kg_mol();
            let v = self.rcs_tank_volume_m3.max(0.01);
            let t = self.rcs_tank_temp_k.max(50.0);
            let p_ideal_bar = (n_mol * R_UNIVERSAL * t / v) / PA_PER_BAR;
            let z = self.rcs_species.compressibility_z(p_ideal_bar, t);
            self.rcs_compressibility_z = z;
            self.rcs_tank_pressure_bar = (p_ideal_bar * z).clamp(0.0, 500.0);
            let dp_reg = (self.rcs_tank_pressure_bar - self.rcs_regulator_bar).max(0.0);
            let t_nozzle = (t - self.rcs_species.joule_thomson_k_per_bar() * dp_reg).clamp(60.0, 420.0);
            let p_feed = self.rcs_tank_pressure_bar.min(self.rcs_regulator_bar).max(0.1);
            let eval = crate::systems::combustion_db::CombustionDatabase::global().query(
                &crate::systems::combustion_db::CombustionQuery {
                    mixture_id: self.rcs_species.mixture_id(),
                    of_ratio: 1.0,
                    pc_bar: p_feed,
                    t_inlet_k: t_nozzle,
                    eps_area: self.rcs_nozzle_eps,
                    p_amb_bar: 0.0,
                    mode: self.equilibrium_mode,
                },
            );
            let z_ref = self.rcs_species.compressibility_z(280.0, 280.0).max(0.5);
            self.rcs_live_isp_s = (eval.isp_s * (z / z_ref).sqrt()).clamp(20.0, 240.0);
            self.rcs_thrust_scale = if self.rcs_tank_pressure_bar >= self.rcs_regulator_bar {
                1.0
            } else {
                (self.rcs_tank_pressure_bar / self.rcs_regulator_bar.max(1.0)).clamp(0.0, 1.0)
            };
        } else {
            self.rcs_compressibility_z = 1.0;
            let fill = (self.rcs_prop_kg / 20.0).clamp(0.0, 1.0);
            self.rcs_tank_pressure_bar = if self.rcs_prop_kg > 1e-4 {
                self.rcs_regulator_bar * (0.45 + 0.55 * fill)
            } else {
                0.0
            };
            let eval = crate::systems::combustion_db::CombustionDatabase::global().query(
                &crate::systems::combustion_db::CombustionQuery {
                    mixture_id: self.rcs_species.mixture_id(),
                    of_ratio: 1.0,
                    pc_bar: self.rcs_tank_pressure_bar.max(1.0),
                    t_inlet_k: self.rcs_tank_temp_k.max(250.0),
                    eps_area: self.rcs_nozzle_eps,
                    p_amb_bar: 0.0,
                    mode: self.equilibrium_mode,
                },
            );
            self.rcs_live_isp_s = eval.isp_s.max(self.rcs_isp_s * 0.75);
            self.rcs_thrust_scale = if self.rcs_prop_kg > 1e-4 { 1.0 } else { 0.0 };
        }
    }

    pub fn extra_prop_total_kg(&self) -> f64 {
        self.extra_tanks.iter().map(|t| t.total_mass_kg()).sum()
    }

    /// O/F-limited usable main propellant (excludes trapped residuals in Standard/Realistic).
    pub fn usable_main_prop_kg(&self, preset: RealismPreset) -> f64 {
        let enforce_res = !matches!(preset, RealismPreset::Simplified);
        if self.lox.total_prop_kg() <= 1e-6 && self.lch4.total_prop_kg() <= 1e-6 {
            return self
                .extra_tanks
                .iter()
                .filter(|t| t.role == "aux")
                .map(|t| t.usable_liquid_kg(enforce_res))
                .sum();
        }
        let lox_u = self.lox.usable_liquid_kg(enforce_res);
        let lch4_u = self.lch4.usable_liquid_kg(enforce_res);
        let of = self.nominal_of_ratio;
        let by_lox = lox_u * (of + 1.0) / of;
        let by_lch4 = lch4_u * (of + 1.0);
        by_lox.min(by_lch4).max(0.0)
    }

    pub fn residual_main_prop_kg(&self) -> f64 {
        self.lox.residual_trapped_kg
            + self.lch4.residual_trapped_kg
            + self
                .extra_tanks
                .iter()
                .map(|t| t.residual_trapped_kg)
                .sum::<f64>()
    }

    pub fn total_ullage_he_kg(&self) -> f64 {
        self.lox.ullage_he_kg + self.lch4.ullage_he_kg
    }

    pub fn total_he_budget_kg(&self) -> f64 {
        self.pressurization.copv_he_kg + self.total_ullage_he_kg()
    }

    pub fn any_prv_open(&self) -> bool {
        self.lox.prv_open || self.lch4.prv_open
    }

    pub fn prv_vent_intensity(&self) -> f32 {
        let rate = self.lox.vent_rate_kg_s + self.lch4.vent_rate_kg_s;
        if self.any_prv_open() {
            (0.35 + (rate * 28.0) as f32).clamp(0.35, 1.0)
        } else {
            0.0
        }
    }

    pub fn is_chilled(&self) -> bool {
        self.feedline_temp_k <= self.feedline_chilled_threshold_k
    }

    pub fn update_conditioning(
        &mut self,
        dt_s: f64,
        preset: RealismPreset,
        axial_accel_m_s2: f64,
        omega_norm_rad_s: f64,
        settling_rcs_active: bool,
        hull_temp_k: f64,
        chamber_temp_k: f64,
        engine_firing: bool,
    ) {
        if dt_s <= 0.0 {
            return;
        }
        // 1. Settling pulse countdown & ullage dynamics
        if self.settling_pulse_timer_s > 0.0 {
            self.settling_pulse_timer_s = (self.settling_pulse_timer_s - dt_s).max(0.0);
        }
        let eff_accel = axial_accel_m_s2 + if settling_rcs_active || self.settling_pulse_timer_s > 0.0 { 0.08 } else { 0.0 };
        if matches!(preset, RealismPreset::Simplified) {
            self.ullage_settled = 1.0;
        } else if eff_accel >= 0.005 {
            let tau_settle = (6.0 / (eff_accel / 0.05).sqrt().clamp(0.5, 4.0)).max(1.5);
            self.ullage_settled = 1.0 - (1.0 - self.ullage_settled) * (-dt_s / tau_settle).exp();
        } else {
            // Sloshes unsettled faster when vehicle tumbles/slews in zero-g.
            let tau_unsettle = (180.0 / (1.0 + 18.0 * omega_norm_rad_s)).max(15.0);
            self.ullage_settled *= (-dt_s / tau_unsettle).exp();
        }

        // 2. Feedline chilldown bleed vs ambient/soakback warming
        if matches!(preset, RealismPreset::Simplified) {
            self.feedline_temp_k = 110.0;
            self.chilldown_active = false;
        } else if engine_firing {
            // Cryo prop flowing rapidly keeps feedline chilled near bulk LOX/LCH4 mean.
            let target = 0.5 * (self.lox.temp_k + self.lch4.temp_k);
            self.feedline_temp_k += (target - self.feedline_temp_k) * (1.0 - (-dt_s / 1.5).exp());
            self.chilldown_active = false;
        } else if self.chilldown_active {
            let bleed_tot_rate = 0.18_f64; // kg/s combined bleed
            let of = self.nominal_of_ratio;
            let dm_lox = (bleed_tot_rate * of / (of + 1.0) * dt_s).min(self.lox.usable_liquid_kg(true));
            let dm_lch4 = (bleed_tot_rate / (of + 1.0) * dt_s).min(self.lch4.usable_liquid_kg(true));
            if dm_lox > 1e-6 && dm_lch4 > 1e-6 {
                self.lox.liquid_kg -= dm_lox;
                self.lch4.liquid_kg -= dm_lch4;
                let target = 108.0;
                self.feedline_temp_k += (target - self.feedline_temp_k) * (1.0 - (-dt_s / 3.8).exp());
                if self.feedline_temp_k <= 115.0 {
                    self.chilldown_active = false;
                }
            } else {
                self.chilldown_active = false;
            }
        } else {
            let soak_target = (0.75 * hull_temp_k + 0.25 * chamber_temp_k.min(480.0)).clamp(110.0, 320.0);
            self.feedline_temp_k += (soak_target - self.feedline_temp_k) * (1.0 - (-dt_s / 600.0).exp());
        }

        // 3. Engine chamber restart thermal lockout hysteresis
        if matches!(preset, RealismPreset::Realistic) {
            if chamber_temp_k > 1950.0 {
                self.thermal_lockout = true;
            } else if chamber_temp_k < 1650.0 {
                self.thermal_lockout = false;
            }
        } else {
            self.thermal_lockout = false;
        }
    }

    /// Evaluate and optionally consume LOX/LCH4 for a VR900 burn step.
    pub fn consume_main_engine(
        &mut self,
        cmd_throttle: f64,
        dt_s: f64,
        preset: RealismPreset,
        chamber_temp_k: f64,
        bus_blackout: bool,
    ) -> MainBurnResult {
        let mut res = MainBurnResult {
            actual_throttle: 0.0,
            thrust_scale: 1.0,
            mdot_lox_kg_s: 0.0,
            mdot_lch4_kg_s: 0.0,
            ignition_event: false,
            flameout: false,
            cavitation: false,
            thermal_lockout: self.thermal_lockout,
        };
        let cmd = cmd_throttle.clamp(0.0, 1.0);
        if cmd <= 0.005 || dt_s <= 0.0 {
            let was_running = matches!(
                self.ignition_state,
                IgnitionState::Running | IgnitionState::LStarRamp
            );
            self.engine_was_lit = false;
            self.last_main_mdot_kg_s = 0.0;
            self.cavitation_warning = false;
            self.ox_rich_warning = false;
            self.fuel_rich_soot_warning = false;
            self.thrust_derate_factor = 1.0;
            if dt_s > 0.0 {
                if was_running {
                    self.ignition_state = IgnitionState::ShutdownPurge;
                    self.ignition_stage_t_s = 0.0;
                }
                match self.ignition_state {
                    IgnitionState::ShutdownPurge => {
                        self.ignition_stage_t_s += dt_s;
                        if self.ignition_stage_t_s >= 0.15 {
                            self.ignition_state = IgnitionState::Cooldown;
                            self.ignition_stage_t_s = 0.0;
                        }
                    }
                    IgnitionState::Cooldown => {
                        self.ignition_stage_t_s += dt_s;
                        if self.ignition_stage_t_s >= self.restart_cooldown_s {
                            self.ignition_state = IgnitionState::Off;
                            self.ignition_stage_t_s = 0.0;
                        }
                    }
                    IgnitionState::Purge
                    | IgnitionState::Chilldown
                    | IgnitionState::IgniterFire
                    | IgnitionState::IgnitionDelay => {
                        self.ignition_state = IgnitionState::Off;
                        self.ignition_stage_t_s = 0.0;
                    }
                    _ => {}
                }
                if self.chamber_pressure_bar > 0.0 {
                    self.chamber_pressure_bar *= (-dt_s / self.chamber_l_star_tau_s.max(0.01)).exp();
                    if self.chamber_pressure_bar < 0.05 {
                        self.chamber_pressure_bar = 0.0;
                    }
                }
            }
            self.last_burn_reason = if self.thermal_lockout {
                "THERMAL LOCK".to_owned()
            } else if self.ignition_state == IgnitionState::Cooldown {
                "COOLDOWN".to_owned()
            } else {
                "READY".to_owned()
            };
            return res;
        }

        if matches!(preset, RealismPreset::Realistic) && bus_blackout {
            self.engine_was_lit = false;
            self.last_burn_reason = "BUS BLACKOUT".to_owned();
            return res;
        }

        if matches!(preset, RealismPreset::Realistic) && (self.thermal_lockout || chamber_temp_k > 1950.0) {
            self.thermal_lockout = true;
            self.engine_was_lit = false;
            res.thermal_lockout = true;
            self.last_burn_reason = "THERMAL LOCK".to_owned();
            return res;
        }

        if matches!(preset, RealismPreset::Realistic) && !self.main_feed_open {
            self.engine_was_lit = false;
            res.flameout = true;
            self.last_burn_reason = "FEED ISOLATED".to_owned();
            return res;
        }

        let enforce_res = !matches!(preset, RealismPreset::Simplified);
        let is_aux_monoprop = self.lox.total_prop_kg() <= 1e-6
            && self.lch4.total_prop_kg() <= 1e-6
            && !self.extra_tanks.is_empty();
        if is_aux_monoprop {
            let aux_avail = self
                .extra_tanks
                .iter()
                .find(|t| t.role == "aux")
                .map(|t| t.usable_liquid_kg(enforce_res))
                .unwrap_or(0.0);
            if aux_avail <= 1e-4 {
                self.engine_was_lit = false;
                res.flameout = true;
                self.last_burn_reason = "PROP DEPLETED".to_owned();
                return res;
            }
            if !self.engine_was_lit {
                if matches!(preset, RealismPreset::Realistic) {
                    if self.igniters_remaining == 0 {
                        res.flameout = true;
                        self.last_burn_reason = "NO IGNITERS".to_owned();
                        return res;
                    }
                    self.igniters_remaining -= 1;
                }
                res.ignition_event = true;
                self.engine_was_lit = true;
            }
            let clamped_cmd = cmd.clamp(self.throttle_min, 1.0);
            let eff_thrust = clamped_cmd * self.main_max_thrust_n;
            let mdot_req = eff_thrust / (self.main_isp_s * G0_M_S2);
            let scale = if mdot_req * dt_s > aux_avail {
                (aux_avail / (mdot_req * dt_s)).clamp(0.0, 1.0)
            } else {
                1.0
            };
            let dm = mdot_req * dt_s * scale;
            if let Some(t) = self.extra_tanks.iter_mut().find(|t| t.role == "aux") {
                t.liquid_kg = (t.liquid_kg - dm).max(0.0);
            }
            self.thrust_derate_factor = 1.0;
            self.last_burn_reason = "NOMINAL".to_owned();
            self.last_main_mdot_kg_s = dm / dt_s;
            res.actual_throttle = clamped_cmd * scale;
            res.thrust_scale = scale;
            res.flameout = scale < 0.01;
            return res;
        }

        let lox_avail = self.lox.usable_liquid_kg(enforce_res);
        let lch4_avail = self.lch4.usable_liquid_kg(enforce_res);
        if lox_avail <= 1e-4 || lch4_avail <= 1e-4 {
            self.engine_was_lit = false;
            res.flameout = true;
            self.last_burn_reason = "PROP DEPLETED".to_owned();
            return res;
        }

        // Phase 9: Explicit multi-stage ignition sequence, finite igniters & ullage/chilldown failures.
        // Simplified & Standard preserve instant-start parity; Realistic runs the full state machine.
        let mut ramp_scale = 1.0_f64;
        if !matches!(preset, RealismPreset::Realistic) {
            if !self.engine_was_lit {
                res.ignition_event = true;
                self.engine_was_lit = true;
                self.ignition_state = IgnitionState::Running;
                self.ignition_failure_cause = IgnitionFailureCause::None;
            }
        } else {
            let mut rem_dt = dt_s;
            let mut loop_guard = 0;
            while rem_dt > 1e-9 && loop_guard < 8 {
                loop_guard += 1;
                match self.ignition_state {
                    IgnitionState::ShutdownPurge => {
                        let need = (0.15 - self.ignition_stage_t_s).max(0.0);
                        if rem_dt < need {
                            self.ignition_stage_t_s += rem_dt;
                            res.thrust_scale = 0.0;
                            self.last_burn_reason = "SHUTDOWN_PURGE".to_owned();
                            return res;
                        }
                        rem_dt -= need;
                        self.ignition_state = IgnitionState::Cooldown;
                        self.ignition_stage_t_s = 0.0;
                    }
                    IgnitionState::Cooldown => {
                        let need = (self.restart_cooldown_s - self.ignition_stage_t_s).max(0.0);
                        if rem_dt < need {
                            self.ignition_stage_t_s += rem_dt;
                            res.thrust_scale = 0.0;
                            self.last_burn_reason = "COOLDOWN".to_owned();
                            return res;
                        }
                        rem_dt -= need;
                        self.ignition_state = IgnitionState::Off;
                        self.ignition_stage_t_s = 0.0;
                    }
                    IgnitionState::Off => {
                        self.ignition_state = IgnitionState::Purge;
                        self.ignition_stage_t_s = 0.0;
                        self.ignition_failure_cause = IgnitionFailureCause::None;
                    }
                    IgnitionState::Purge => {
                        let purge_dur = 0.03;
                        let need = (purge_dur - self.ignition_stage_t_s).max(0.0);
                        if rem_dt < need {
                            self.ignition_stage_t_s += rem_dt;
                            res.thrust_scale = 0.0;
                            if self.ullage_settled < self.min_ullage_settled {
                                res.cavitation = true;
                                self.cavitation_warning = true;
                                self.ignition_failure_cause = IgnitionFailureCause::UllageVapor;
                            } else if self.feedline_temp_k > self.chilldown_req_k {
                                self.ignition_failure_cause = IgnitionFailureCause::WarmFeedline;
                            }
                            self.last_burn_reason = "PURGE".to_owned();
                            return res;
                        }
                        rem_dt -= need;
                        if self.feedline_temp_k > self.chilldown_req_k {
                            self.ignition_state = IgnitionState::Chilldown;
                            self.ignition_stage_t_s = 0.0;
                            self.ignition_failure_cause = IgnitionFailureCause::WarmFeedline;
                        } else {
                            self.ignition_state = IgnitionState::IgniterFire;
                            self.ignition_stage_t_s = 0.0;
                        }
                    }
                    IgnitionState::Chilldown => {
                        if self.feedline_temp_k > self.chilldown_req_k {
                            self.ignition_stage_t_s += rem_dt;
                            self.ignition_failure_cause = IgnitionFailureCause::WarmFeedline;
                            self.last_burn_reason = "WARM FEEDLINE".to_owned();
                            res.thrust_scale = 0.0;
                            if self.ullage_settled < self.min_ullage_settled {
                                res.cavitation = true;
                                self.cavitation_warning = true;
                            }
                            return res;
                        }
                        self.ignition_state = IgnitionState::IgniterFire;
                        self.ignition_stage_t_s = 0.0;
                    }
                    IgnitionState::IgniterFire => {
                        let unlimited = self.igniter_type == crate::craft::IgniterType::Hypergolic
                            && self.igniters_max == 0;
                        if !unlimited {
                            if self.igniters_remaining == 0 {
                                res.flameout = true;
                                res.thrust_scale = 0.0;
                                self.ignition_failure_cause = IgnitionFailureCause::NoIgniters;
                                self.last_burn_reason = "NO IGNITERS".to_owned();
                                self.ignition_state = IgnitionState::Off;
                                return res;
                            }
                            self.igniters_remaining -= 1;
                        }
                        self.ignition_attempts = self.ignition_attempts.saturating_add(1);

                        // Check minimum helium feed pressure
                        let p_min_chk = (self.lox.pressure_bar.min(self.lch4.pressure_bar)
                            - self.main_feed_drop_bar)
                            .max(0.0);
                        if p_min_chk < self.pressurization.min_feed_bar * 0.55 {
                            res.flameout = true;
                            res.thrust_scale = 0.0;
                            self.ignition_failure_cause = IgnitionFailureCause::HeLow;
                            self.last_burn_reason = "HE LOW".to_owned();
                            self.ignition_state = IgnitionState::Cooldown;
                            self.ignition_stage_t_s = 0.0;
                            return res;
                        }

                        // Evaluate ullage vapor / failed-start / sputter / hard-start risks
                        let mut extra_delay = 0.0_f64;
                        if self.ullage_settled < self.min_ullage_settled {
                            let sev = ((self.min_ullage_settled - self.ullage_settled)
                                / self.min_ullage_settled.max(0.1))
                            .clamp(0.0, 1.0);
                            let u = splitmix64_unit(
                                self.ignition_attempts
                                    .wrapping_mul(0x517C_C1B7_2722_0A95)
                                    ^ self.ullage_settled.to_bits(),
                            );
                            res.cavitation = true;
                            self.cavitation_warning = true;
                            self.ignition_failure_cause = IgnitionFailureCause::UllageVapor;
                            // Severe unsettled vapor bubble -> failed ignition (consumes igniter + small prop puff)
                            if self.ullage_settled < 0.20 || u < 0.45 * sev {
                                self.lox.liquid_kg = (self.lox.liquid_kg - 0.12).max(0.0);
                                self.lch4.liquid_kg = (self.lch4.liquid_kg - 0.035).max(0.0);
                                res.flameout = true;
                                res.thrust_scale = 0.0;
                                self.last_burn_reason = "ULLAGE VAPOR".to_owned();
                                self.ignition_state = IgnitionState::Cooldown;
                                self.ignition_stage_t_s = 0.0;
                                return res;
                            }
                            extra_delay += 0.12 * sev;
                            self.ignition_sputter_timer_s = (1.0 + 1.6 * sev).max(self.ignition_sputter_timer_s);
                            if u > (1.0 - self.hard_start_risk * sev) {
                                self.hard_start_events = self.hard_start_events.saturating_add(1);
                                self.ignition_failure_cause = IgnitionFailureCause::HardStart;
                                self.chamber_pressure_bar = (self.nominal_pc_bar * 1.42).max(self.chamber_pressure_bar);
                            }
                        }
                        self.effective_ignition_delay_s =
                            (self.ignition_delay_s + extra_delay).clamp(0.05, 0.35);
                        self.ignition_state = IgnitionState::IgnitionDelay;
                        self.ignition_stage_t_s = 0.0;
                    }
                    IgnitionState::IgnitionDelay => {
                        let need = (self.effective_ignition_delay_s - self.ignition_stage_t_s).max(0.0);
                        if rem_dt < need {
                            self.ignition_stage_t_s += rem_dt;
                            res.thrust_scale = 0.0;
                            if self.ullage_settled < self.min_ullage_settled {
                                res.cavitation = true;
                                self.cavitation_warning = true;
                            }
                            self.last_burn_reason = if self.ignition_failure_cause == IgnitionFailureCause::UllageVapor {
                                "ULLAGE VAPOR".to_owned()
                            } else {
                                "IGNITION_DELAY".to_owned()
                            };
                            return res;
                        }
                        rem_dt -= need;
                        self.ignition_state = IgnitionState::LStarRamp;
                        self.ignition_stage_t_s = 0.0;
                        res.ignition_event = true;
                        self.engine_was_lit = true;
                    }
                    IgnitionState::LStarRamp => {
                        let ramp_dur = (3.0 * self.chamber_l_star_tau_s).clamp(0.05, 0.35);
                        self.ignition_stage_t_s += rem_dt;
                        if self.ignition_stage_t_s < ramp_dur {
                            ramp_scale = (0.18 + 0.82 * (self.ignition_stage_t_s / ramp_dur)).clamp(0.18, 1.0);
                            break;
                        } else {
                            self.ignition_state = IgnitionState::Running;
                            self.ignition_stage_t_s = 0.0;
                            ramp_scale = 1.0;
                            break;
                        }
                    }
                    IgnitionState::Running => {
                        self.engine_was_lit = true;
                        if self.ignition_sputter_timer_s > 0.0 {
                            self.ignition_sputter_timer_s = (self.ignition_sputter_timer_s - rem_dt).max(0.0);
                            let osc = 0.68 + 0.24 * (self.ignition_sputter_timer_s * 34.0).sin();
                            ramp_scale = osc.clamp(0.42, 0.94);
                            res.cavitation = true;
                            self.cavitation_warning = true;
                        }
                        break;
                    }
                }
            }
        }

        // Derates: ullage settling, feedline chilldown, tank pressure
        let mut derate = ramp_scale;
        let mut reason = "NOMINAL";
        if matches!(preset, RealismPreset::Realistic) {
            if self.ullage_settled < 0.35 {
                res.cavitation = true;
                self.cavitation_warning = true;
                derate *= (0.25 + 1.5 * self.ullage_settled).clamp(0.25, 0.78);
                reason = "ULLAGE CAVIT";
            } else {
                self.cavitation_warning = false;
            }
            if !self.is_chilled() {
                let warm_excess =
                    ((self.feedline_temp_k - self.feedline_chilled_threshold_k) / 100.0)
                        .clamp(0.0, 1.0);
                derate *= 1.0 - 0.35 * warm_excess;
                reason = "WARM FEEDLINE";
            }
            let p_min = (self.lox.pressure_bar.min(self.lch4.pressure_bar)
                - self.main_feed_drop_bar)
                .max(0.0);
            if p_min < self.pressurization.min_feed_bar {
                let p_fac = (p_min / self.pressurization.min_feed_bar).clamp(0.35, 1.0);
                derate *= p_fac;
                res.cavitation = true;
                self.cavitation_warning = true;
                reason = "LOW ULLAGE P";
            }
        } else {
            self.cavitation_warning = false;
        }

        self.thrust_derate_factor = derate;
        self.last_burn_reason = reason.to_owned();

        let clamped_cmd = cmd.clamp(self.throttle_min, 1.0);
        // Phase 8: Forward ΔP orifice flow solver — upstream tank pressure, density ρ(T), and
        // latch-valve conductance independently set ṁ_ox and ṁ_fuel, which then determine delivered
        // O/F and steady-state chamber pressure P_c = (ṁ_tot · c* · η_c*) / A_t!
        let dp_ox = (self.lox.pressure_bar - self.main_feed_drop_bar * 0.5).max(0.25);
        let dp_fu = (self.lch4.pressure_bar - self.main_feed_drop_bar * 0.5).max(0.25);
        let rho_ox = (CryoSpecies::Lox.rho_liq_kg_m3() * (1.0 - 0.0042 * (self.lox.temp_k - 90.2)))
            .clamp(850.0, 1250.0);
        let rho_fu = (CryoSpecies::Lch4.rho_liq_kg_m3() * (1.0 - 0.0033 * (self.lch4.temp_k - 111.7)))
            .clamp(300.0, 460.0);
        let ox_cond = self.ox_valve_throttle.clamp(0.05, 1.5) * (dp_ox * rho_ox / (3.1 * 1141.0)).sqrt();
        let fu_cond = self.fuel_valve_throttle.clamp(0.05, 1.5) * (dp_fu * rho_fu / (3.1 * 422.4)).sqrt();

        let nom_of = self.nominal_of_ratio.max(0.5);
        let mdot_nom_tot = self.main_max_thrust_n / (self.main_isp_s.max(80.0) * G0_M_S2);
        let mdot_nom_ox = mdot_nom_tot * nom_of / (nom_of + 1.0);
        let mdot_nom_fu = mdot_nom_tot / (nom_of + 1.0);

        // Choking one leg reduces P_c, slightly raising ΔP on the unchoked leg (weak back-pressure
        // coupling ~10%) rather than artificially forcing total ṁ constant.
        let flow_frac_est = (ox_cond * nom_of + fu_cond) / (nom_of + 1.0);
        let backp_relief = (1.0 + 0.12 * (1.0 - flow_frac_est).clamp(-0.3, 0.5)).clamp(0.92, 1.08);
        let (mdot_ox_fwd, mdot_fu_fwd, delivered_of) = if matches!(preset, RealismPreset::Simplified) {
            let mt = mdot_nom_tot * clamped_cmd * derate;
            (mt * nom_of / (nom_of + 1.0), mt / (nom_of + 1.0), nom_of)
        } else {
            let mo = mdot_nom_ox * clamped_cmd * derate * ox_cond * backp_relief;
            let mf = mdot_nom_fu * clamped_cmd * derate * fu_cond * backp_relief;
            let of_raw = (mo / mf.max(1e-6)).clamp(1.8, 5.5);
            (mo, mf, of_raw)
        };
        let mdot_tot_fwd = (mdot_ox_fwd + mdot_fu_fwd).max(1e-6);

        let t_inlet = 0.5 * (self.lox.temp_k + self.lch4.temp_k);
        // Nominal reference c*·η_c* for chamber pressure scaling P_c ∝ ṁ_tot · c* · η_c*
        let comb_nom = crate::systems::combustion_db::CombustionDatabase::global().query(
            &crate::systems::combustion_db::CombustionQuery {
                mixture_id: &self.mixture_id,
                of_ratio: nom_of,
                pc_bar: self.nominal_pc_bar.max(1.0),
                t_inlet_k: 110.0,
                eps_area: self.nozzle_expansion_ratio,
                p_amb_bar: 0.0,
                mode: self.equilibrium_mode,
            },
        );
        let cstar_eta_nom = (comb_nom.c_star_m_s * comb_nom.eta_c_star).max(100.0);
        let pc_guess = (self.nominal_pc_bar * (mdot_tot_fwd / mdot_nom_tot.max(1e-6))).clamp(1.0, self.nominal_pc_bar * 1.35);
        let comb_pre = crate::systems::combustion_db::CombustionDatabase::global().query(
            &crate::systems::combustion_db::CombustionQuery {
                mixture_id: &self.mixture_id,
                of_ratio: delivered_of,
                pc_bar: pc_guess,
                t_inlet_k: t_inlet,
                eps_area: self.nozzle_expansion_ratio,
                p_amb_bar: 0.0,
                mode: self.equilibrium_mode,
            },
        );
        let target_pc = if matches!(preset, RealismPreset::Simplified) {
            self.nominal_pc_bar * clamped_cmd * derate
        } else {
            let cstar_ratio = (comb_pre.c_star_m_s * comb_pre.eta_c_star / cstar_eta_nom).clamp(0.55, 1.15);
            (self.nominal_pc_bar * (mdot_tot_fwd / mdot_nom_tot.max(1e-6)) * cstar_ratio).clamp(0.5, self.nominal_pc_bar * 1.35)
        };
        let alpha_lstar = 1.0 - (-dt_s / self.chamber_l_star_tau_s.max(0.01)).exp();
        self.chamber_pressure_bar += (target_pc - self.chamber_pressure_bar) * alpha_lstar;
        let pc_eval = self.chamber_pressure_bar.max(1.0);
        let comb = crate::systems::combustion_db::CombustionDatabase::global().query(
            &crate::systems::combustion_db::CombustionQuery {
                mixture_id: &self.mixture_id,
                of_ratio: delivered_of,
                pc_bar: pc_eval,
                t_inlet_k: t_inlet,
                eps_area: self.nozzle_expansion_ratio,
                p_amb_bar: 0.0,
                mode: self.equilibrium_mode,
            },
        );
        self.last_combustion = comb;
        self.ox_rich_warning = delivered_of > self.nominal_of_ratio * 1.20;
        self.fuel_rich_soot_warning = delivered_of < self.nominal_of_ratio * 0.78 || comb.exhaust.soot > 0.008;
        if self.ox_rich_warning {
            self.last_burn_reason = "OX-RICH THROAT".to_owned();
        } else if self.fuel_rich_soot_warning {
            self.last_burn_reason = "FUEL-RICH SOOT".to_owned();
        }

        let eff_isp = if matches!(preset, RealismPreset::Simplified) {
            self.main_isp_s
        } else {
            comb.isp_s.max(80.0)
        };
        let lstar_frac = if target_pc > 0.1 {
            (self.chamber_pressure_bar / target_pc).clamp(0.05, 1.15)
        } else {
            1.0
        };
        let eff_thrust = if matches!(preset, RealismPreset::Simplified) {
            clamped_cmd * self.main_max_thrust_n * derate
        } else {
            mdot_tot_fwd * eff_isp * G0_M_S2 * lstar_frac
        };
        let mdot_lox_req = mdot_ox_fwd;
        let mdot_lch4_req = mdot_fu_fwd;

        let scale_lox = if mdot_lox_req * dt_s > lox_avail {
            lox_avail / (mdot_lox_req * dt_s)
        } else {
            1.0
        };
        let scale_lch4 = if mdot_lch4_req * dt_s > lch4_avail {
            lch4_avail / (mdot_lch4_req * dt_s)
        } else {
            1.0
        };
        let scale = scale_lox.min(scale_lch4).clamp(0.0, 1.0);

        let dm_lox = mdot_lox_req * dt_s * scale;
        let dm_lch4 = mdot_lch4_req * dt_s * scale;
        self.lox.liquid_kg = (self.lox.liquid_kg - dm_lox).max(0.0);
        self.lch4.liquid_kg = (self.lch4.liquid_kg - dm_lch4).max(0.0);
        if dm_lch4 > 1e-12 {
            self.live_of_ratio = dm_lox / dm_lch4;
        }
        self.last_main_mdot_kg_s = (dm_lox + dm_lch4) / dt_s;

        res.actual_throttle = (eff_thrust / self.main_max_thrust_n.max(1.0) * scale).clamp(0.0, 1.0);
        res.thrust_scale = derate * scale;
        res.mdot_lox_kg_s = dm_lox / dt_s;
        res.mdot_lch4_kg_s = dm_lch4 / dt_s;
        res.flameout = scale < 0.01;
        res
    }

    /// Filter RCS commands through quad latch valves (isolation & stuck-open faults),
    /// apply momentary test-fire timers, track per-thruster pulses, and consume propellant.
    pub fn filter_and_consume_rcs(
        &mut self,
        rcs_throttle: &mut [f64],
        max_thrust_per_nozzle_n: &[f64],
        dt_s: f64,
        preset: RealismPreset,
        bus_blackout: bool,
    ) -> (u16, f64, u64) {
        let mut mask = 0u16;
        let mut f_sum = 0.0_f64;
        let mut pulses = 0u64;

        if self.thruster_pulses.len() < rcs_throttle.len() {
            self.thruster_pulses.resize(rcs_throttle.len(), 0);
        }
        if self.thruster_test_fire_timer_s.len() < rcs_throttle.len() {
            self.thruster_test_fire_timer_s.resize(rcs_throttle.len(), 0.0);
        }

        for (i, u) in rcs_throttle.iter_mut().enumerate() {
            let quad = self
                .rcs_quad_indices
                .get(i)
                .copied()
                .map(|q| (q as usize).min(3))
                .unwrap_or_else(|| (i / 4).min(3));
            let valve = &self.rcs_quad_valves[quad];
            if self.thruster_test_fire_timer_s[i] > 0.0 {
                self.thruster_test_fire_timer_s[i] =
                    (self.thruster_test_fire_timer_s[i] - dt_s.max(0.0)).max(0.0);
                if valve.is_passing() && self.rcs_prop_kg > 1e-6 && !bus_blackout {
                    *u = 1.0;
                }
            }
            if !valve.is_passing() || self.rcs_prop_kg <= 1e-6 {
                *u = 0.0;
                continue;
            }
            if (valve.is_forced_open() || self.rcs_quad_stuck_open[quad]) && i % 4 == 0 {
                *u = 1.0;
            } else if matches!(preset, RealismPreset::Realistic) && bus_blackout {
                *u = 0.0;
            }
            *u = u.clamp(0.0, 1.0);
            if *u > 0.01 {
                if i < 16 {
                    mask |= 1u16 << i;
                }
                pulses += 1;
                self.thruster_pulses[i] += 1;
                let f_nozzle = max_thrust_per_nozzle_n.get(i).copied().unwrap_or(4.45);
                f_sum += *u * f_nozzle;
            }
        }

        // Leak flow when a quad manifold has a leak fault and its latch valve hasn't been closed.
        let mut leak_mdot = 0.0_f64;
        for q in &self.rcs_quad_valves {
            if q.is_leaking() {
                leak_mdot += 0.008;
            }
        }

        let thrust_mdot = if !matches!(preset, RealismPreset::Simplified) && f_sum > 0.0 {
            (f_sum * self.rcs_thrust_scale) / (self.rcs_live_isp_s.max(20.0) * G0_M_S2)
        } else {
            0.0
        };
        let total_mdot = thrust_mdot + leak_mdot;
        if dt_s > 0.0 && total_mdot > 0.0 {
            let old_m = self.rcs_prop_kg.max(1e-6);
            let dm = (total_mdot * dt_s).min(self.rcs_prop_kg);
            let new_m = (self.rcs_prop_kg - dm).max(0.0);
            if self.rcs_species.is_cold_gas() && new_m > 1e-4 {
                let ratio = (new_m / old_m).clamp(0.5, 1.0);
                let exp_cool = (self.rcs_species.gamma() - 1.0) * 0.35;
                self.rcs_tank_temp_k = (self.rcs_tank_temp_k * ratio.powf(exp_cool)).clamp(120.0, 340.0);
            }
            self.rcs_prop_kg = new_m;
            self.last_rcs_mdot_kg_s = dm / dt_s;
            self.recompute_rcs_thermo();
        } else {
            if dt_s > 0.0 && self.rcs_species.is_cold_gas() {
                // Slow thermal recovery toward spacecraft bay (~280 K) between RCS firings.
                let alpha = 1.0 - (-dt_s / 180.0).exp();
                self.rcs_tank_temp_k += (280.0 - self.rcs_tank_temp_k) * alpha;
                self.recompute_rcs_thermo();
            }
            self.last_rcs_mdot_kg_s = 0.0;
        }
        (mask, f_sum * self.rcs_thrust_scale, pulses)
    }

    pub fn active_cryocooler_power_w(&self, breaker_closed: bool) -> f64 {
        if self.cryocooler_equipped && self.cryocooler_enabled && breaker_closed {
            self.cryocooler_power_w
        } else {
            0.0
        }
    }

    pub fn active_cryocooler_cooling_w(&self, breaker_closed: bool) -> f64 {
        if self.cryocooler_equipped && self.cryocooler_enabled && breaker_closed {
            self.cryocooler_cooling_w
        } else {
            0.0
        }
    }

    /// Evaluate VR900 main-engine thrust with Earth ambient backpressure (`P_a = 0` exact in lunar vacuum).
    pub fn vr900_thrust_with_ambient_pressure(
        &self,
        f_vac_n: f64,
        isp_vac_s: f64,
        p_ambient_pa: f64,
    ) -> crate::earth_env::NozzleBackpressureResult {
        // VR900 exit radius = 0.208 m (crafts/nova_c/model.toml), high-area-ratio vacuum bell (P_e ≈ 2.2 kPa)
        const VR900_EXIT_AREA_M2: f64 = core::f64::consts::PI * 0.208 * 0.208;
        const VR900_EXIT_PRESSURE_PA: f64 = 2_200.0;
        crate::earth_env::nozzle_thrust_with_backpressure(
            f_vac_n,
            isp_vac_s,
            p_ambient_pa,
            VR900_EXIT_AREA_M2,
            VR900_EXIT_PRESSURE_PA,
        )
    }
}
