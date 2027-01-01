//! Electrical Power System (EPS): solar arrays, extensible power generators (fuel cell, RTG,
//! fission surface), multi-string Li-ion battery pack with voltage sag & DoD wear, PDU breakers,
//! dynamic load bus, priority load shedding, and blackout recovery.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::systems::campaign_contract::{ResourceId, VehicleSpec};
use crate::systems::comms::CommsTxMode;
use crate::systems::RealismPreset;

const SOLAR_CONSTANT_W_M2: f64 = 1_361.0;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SolarPanelSpec {
    pub id: String,
    pub area_m2: f64,
    pub efficiency: f64,
    /// Unit outward normal in spacecraft body frame.
    pub normal_body: [f64; 3],
    pub self_shadow_factor: f64,
    #[serde(default)]
    pub pos_body_m: [f64; 3],
    #[serde(default)]
    pub sun_tracking: bool,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SolarPanelTelemetry {
    pub id: String,
    pub area_m2: f64,
    pub sun_tracking: bool,
    pub cos_theta: f64,
    pub self_shadow_frac: f64,
    pub dust_loss_frac: f64,
    pub power_w: f64,
    pub temp_k: f64,
}

/// Extensible power generation source enum (trait-backed interface for campaign tech tree).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum PowerGeneratorKind {
    SolarArray {
        panels: Vec<SolarPanelSpec>,
        sun_tracking: bool,
        radiation_degradation_eta: f64,
    },
    FuelCell {
        max_electric_w: f64,
        fuel_resource: ResourceId,
        oxidizer_kg_per_kwh: f64,
        fuel_kg_per_kwh: f64,
        efficiency: f64,
        enabled: bool,
    },
    Rtg {
        base_electric_w: f64,
        thermal_w: f64,
        half_life_yr: f64,
    },
    FissionSurface {
        max_electric_w: f64,
        thermal_w: f64,
        throttle: f64,
    },
}

pub trait PowerGenerator {
    fn electrical_output_w(
        &self,
        sun_dir_body: [f64; 3],
        eclipse_vis: f64,
        array_temp_k: f64,
        met_s: f64,
    ) -> f64;
}

impl PowerGenerator for PowerGeneratorKind {
    fn electrical_output_w(
        &self,
        sun_dir_body: [f64; 3],
        eclipse_vis: f64,
        array_temp_k: f64,
        met_s: f64,
    ) -> f64 {
        match self {
            PowerGeneratorKind::SolarArray {
                panels,
                sun_tracking,
                radiation_degradation_eta,
            } => {
                if eclipse_vis <= 1e-4 {
                    return 0.0;
                }
                let sn = (sun_dir_body[0] * sun_dir_body[0]
                    + sun_dir_body[1] * sun_dir_body[1]
                    + sun_dir_body[2] * sun_dir_body[2])
                    .sqrt()
                    .max(1e-9);
                let s = [sun_dir_body[0] / sn, sun_dir_body[1] / sn, sun_dir_body[2] / sn];
                // Cell temperature efficiency derating (hot sunlit drops ~0.42%/K above 25 C).
                let temp_eta = (1.0 - 0.0042 * (array_temp_k - 298.15)).clamp(0.65, 1.15);
                let mut total = 0.0;
                for p in panels {
                    let cos_theta = if *sun_tracking {
                        1.0
                    } else {
                        (p.normal_body[0] * s[0]
                            + p.normal_body[1] * s[1]
                            + p.normal_body[2] * s[2])
                            .max(0.0)
                    };
                    total += SOLAR_CONSTANT_W_M2
                        * p.area_m2
                        * p.efficiency
                        * cos_theta
                        * eclipse_vis
                        * p.self_shadow_factor
                        * temp_eta
                        * radiation_degradation_eta.clamp(0.2, 1.0);
                }
                total
            }
            PowerGeneratorKind::FuelCell {
                max_electric_w,
                efficiency,
                enabled,
                ..
            } => {
                if *enabled {
                    max_electric_w * efficiency.clamp(0.0, 1.0)
                } else {
                    0.0
                }
            }
            PowerGeneratorKind::Rtg {
                base_electric_w,
                half_life_yr,
                ..
            } => {
                let years = met_s / (365.25 * 86_400.0);
                base_electric_w * 0.5_f64.powf(years / half_life_yr.max(1.0))
            }
            PowerGeneratorKind::FissionSurface {
                max_electric_w,
                throttle,
                ..
            } => max_electric_w * throttle.clamp(0.0, 1.0),
        }
    }
}

/// Multi-string Li-ion battery pack with OCV(SoC, T), R_int voltage sag, cold lockout & DoD wear.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BatteryPack {
    pub nominal_capacity_wh: f64,
    pub strings_total: u8,
    pub strings_active: u8,
    pub soc: f64,
    pub temp_k: f64,
    pub equivalent_cycles: f64,
    pub coulombic_eff: f64,
    pub max_charge_c: f64,
    pub max_discharge_c: f64,
    pub v_oc_v: f64,
    pub r_int_ohm: f64,
    pub bus_voltage_v: f64,
    pub current_a: f64,
    pub cold_charge_lockout: bool,
    pub joule_heat_w: f64,
    /// 2-RC Thevenin fast polarization branch (R1, C1, V_rc1; tau1 ~ 3 s).
    #[serde(default = "default_r1_ohm")]
    pub r1_ohm: f64,
    #[serde(default = "default_c1_f")]
    pub c1_f: f64,
    #[serde(default)]
    pub v_rc1_v: f64,
    /// 2-RC Thevenin slow diffusion branch (R2, C2, V_rc2; tau2 ~ 60 s).
    #[serde(default = "default_r2_ohm")]
    pub r2_ohm: f64,
    #[serde(default = "default_c2_f")]
    pub c2_f: f64,
    #[serde(default)]
    pub v_rc2_v: f64,
    /// Per-cell-group voltage imbalance offsets (V) across 4 cell groups.
    #[serde(default)]
    pub cell_group_imbalance_v: [f64; 4],
    /// Cumulative BMS cold-soak lithium-plating degradation event counter.
    #[serde(default)]
    pub plating_degradation_count: u32,
    /// Operator-guarded override allowing charge below 0 C on Realistic preset (default false).
    #[serde(default)]
    pub cold_charge_inhibit_override: bool,
}

fn default_r1_ohm() -> f64 { 0.045 }
fn default_c1_f() -> f64 { 65.0 }
fn default_r2_ohm() -> f64 { 0.065 }
fn default_c2_f() -> f64 { 900.0 }

impl BatteryPack {
    pub fn from_spec(spec: &VehicleSpec) -> Self {
        let mut b = Self {
            nominal_capacity_wh: spec.battery_nominal_wh,
            strings_total: spec.battery_strings.max(1),
            strings_active: spec.battery_strings.max(1),
            soc: 0.92,
            temp_k: 288.0,
            equivalent_cycles: 0.0,
            coulombic_eff: 0.97,
            max_charge_c: 0.5,
            max_discharge_c: 2.0,
            v_oc_v: 28.6,
            r_int_ohm: 0.08,
            bus_voltage_v: 28.4,
            current_a: 0.0,
            cold_charge_lockout: false,
            joule_heat_w: 0.0,
            r1_ohm: default_r1_ohm(),
            c1_f: default_c1_f(),
            v_rc1_v: 0.0,
            r2_ohm: default_r2_ohm(),
            c2_f: default_c2_f(),
            v_rc2_v: 0.0,
            cell_group_imbalance_v: [0.004, -0.003, 0.002, -0.003],
            plating_degradation_count: 0,
            cold_charge_inhibit_override: false,
        };
        b.update_electrical_model_dt(0.0, 0.0);
        b
    }

    pub fn effective_capacity_wh(&self) -> f64 {
        let string_frac = (self.strings_active as f64 / self.strings_total.max(1) as f64).clamp(0.0, 1.0);
        let fade = (1.0 - 0.0004 * self.equivalent_cycles).clamp(0.65, 1.0);
        self.nominal_capacity_wh * string_frac * fade
    }

    pub fn stored_wh(&self) -> f64 {
        self.effective_capacity_wh() * self.soc.clamp(0.0, 1.0)
    }

    pub fn max_cell_imbalance_v(&self) -> f64 {
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for v in self.cell_group_imbalance_v {
            lo = lo.min(v);
            hi = hi.max(v);
        }
        (hi - lo).max(0.0)
    }

    pub fn update_electrical_model(&mut self, net_power_w: f64) {
        self.update_electrical_model_dt(net_power_w, 0.0);
    }

    pub fn update_electrical_model_dt(&mut self, net_power_w: f64, dt_s: f64) {
        let s = self.soc.clamp(0.0, 1.0);
        // 7S Li-ion pack: ~22.8 V empty -> 29.4 V full
        let t_corr = ((self.temp_k - 285.0) * 0.012).clamp(-0.8, 0.3);
        self.v_oc_v = (22.8 + 5.8 * s + 0.8 * s * s + t_corr).clamp(20.0, 29.8);
        let str_n = self.strings_active.max(1) as f64;
        let cold_mult = (1.0 + ((285.0 - self.temp_k).max(0.0) / 18.0).powf(1.5)).min(5.0);
        let soc_mult = if s < 0.15 { 1.0 + (0.15 - s) * 8.0 } else { 1.0 };
        self.r_int_ohm = (0.21 / str_n) * cold_mult * soc_mult;
        self.cold_charge_lockout = self.temp_k < 273.15;

        let v_eff_oc = (self.v_oc_v - self.v_rc1_v - self.v_rc2_v).max(16.0);
        // Solve V_bus * I = -net_power_w (positive I = discharging)
        let p_dis = -net_power_w;
        let disc = (v_eff_oc * v_eff_oc - 4.0 * self.r_int_ohm * p_dis).max(1.0);
        let v_bus = 0.5 * (v_eff_oc + disc.sqrt());
        let i_a = p_dis / v_bus.max(1.0);
        self.current_a = i_a;

        // Advance 2-RC Thevenin polarization voltages (exact exponential integration)
        if dt_s > 0.0 {
            let r1_eff = (self.r1_ohm / str_n) * cold_mult;
            let r2_eff = (self.r2_ohm / str_n) * cold_mult;
            let tau1 = (r1_eff * self.c1_f).max(0.2);
            let tau2 = (r2_eff * self.c2_f).max(5.0);
            let e1 = (-dt_s / tau1).exp();
            let e2 = (-dt_s / tau2).exp();
            self.v_rc1_v = (self.v_rc1_v * e1 + i_a * r1_eff * (1.0 - e1)).clamp(-1.5, 3.5);
            self.v_rc2_v = (self.v_rc2_v * e2 + i_a * r2_eff * (1.0 - e2)).clamp(-1.5, 3.5);
            // Subtle cell-group drift under high discharge current
            let drift = (i_a.abs() * 1e-6 * dt_s).min(0.002);
            self.cell_group_imbalance_v[0] = (self.cell_group_imbalance_v[0] + drift * 0.5).clamp(-0.08, 0.08);
            self.cell_group_imbalance_v[1] = (self.cell_group_imbalance_v[1] - drift * 0.4).clamp(-0.08, 0.08);
        }

        self.bus_voltage_v =
            (self.v_oc_v - i_a * self.r_int_ohm - self.v_rc1_v - self.v_rc2_v).clamp(18.0, 30.2);
        let p_rc = (self.v_rc1_v * i_a).abs() * 0.5 + (self.v_rc2_v * i_a).abs() * 0.5;
        self.joule_heat_w = (i_a * i_a * self.r_int_ohm + p_rc).clamp(0.0, 220.0);
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum PowerBranchId {
    Avionics,
    Heaters,
    NavTrn,
    Comms,
    Cryocooler,
    Payload,
    BusTie,
}

impl PowerBranchId {
    pub const ALL: [PowerBranchId; 7] = [
        PowerBranchId::Avionics,
        PowerBranchId::Heaters,
        PowerBranchId::NavTrn,
        PowerBranchId::Comms,
        PowerBranchId::Cryocooler,
        PowerBranchId::Payload,
        PowerBranchId::BusTie,
    ];

    pub const fn short_label(self) -> &'static str {
        match self {
            PowerBranchId::Avionics => "AVN",
            PowerBranchId::Heaters => "HTR",
            PowerBranchId::NavTrn => "TRN",
            PowerBranchId::Comms => "COM",
            PowerBranchId::Cryocooler => "CRY",
            PowerBranchId::Payload => "PAY",
            PowerBranchId::BusTie => "TIE",
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum FuseState {
    #[default]
    Intact,
    Tripped,
    Blown,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct BreakerState {
    pub closed: bool,
    pub auto_shed: bool,
    pub load_w: f64,
    #[serde(default)]
    pub fuse: FuseState,
    #[serde(default = "default_harness_r")]
    pub harness_resistance_ohm: f64,
    #[serde(default)]
    pub harness_loss_w: f64,
    #[serde(default)]
    pub harness_v_drop_v: f64,
    /// True for one-shot pyro/glass fuses (cannot be reset once Blown); false for resettable e-breakers.
    #[serde(default)]
    pub is_one_shot_fuse: bool,
}

fn default_harness_r() -> f64 {
    0.045
}

impl Default for BreakerState {
    fn default() -> Self {
        Self {
            closed: true,
            auto_shed: false,
            load_w: 0.0,
            fuse: FuseState::Intact,
            harness_resistance_ohm: default_harness_r(),
            harness_loss_w: 0.0,
            harness_v_drop_v: 0.0,
            is_one_shot_fuse: false,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct EpsState {
    pub generators: Vec<PowerGeneratorKind>,
    pub battery: BatteryPack,
    pub breakers: BTreeMap<PowerBranchId, BreakerState>,
    pub solar_w: f64,
    pub generator_w: f64,
    pub total_load_w: f64,
    pub net_w: f64,
    pub eclipse_vis: f64,
    pub avionics_safe_mode: bool,
    pub bus_blackout: bool,
    pub load_shed_active: bool,
    pub payload_power_w: f64,
    pub time_to_empty_s: Option<f64>,
    pub time_to_full_s: Option<f64>,
    pub rcs_actuation_w: f64,
    pub tvc_actuation_w: f64,
    pub waste_heat_avionics_w: f64,
    #[serde(default)]
    pub panel_telemetry: Vec<SolarPanelTelemetry>,
    #[serde(default)]
    pub dust_coating_frac: f64,
    #[serde(default = "default_hull_radius")]
    pub hull_radius_m: f64,
    #[serde(default)]
    pub hull_center_xy_m: [f64; 2],
    #[serde(default = "default_hull_z_min")]
    pub hull_z_min_m: f64,
    #[serde(default = "default_hull_z_max")]
    pub hull_z_max_m: f64,
    #[serde(default)]
    pub extra_avionics_load_w: f64,
    #[serde(default = "default_bus_v")]
    pub bus_a_voltage_v: f64,
    #[serde(default = "default_bus_v")]
    pub bus_b_voltage_v: f64,
    #[serde(default = "default_bus_on")]
    pub bus_a_online: bool,
    #[serde(default = "default_bus_on")]
    pub bus_b_online: bool,
    #[serde(default = "default_bus_on")]
    pub bus_tie_closed: bool,
}

fn default_bus_v() -> f64 { 28.0 }
fn default_bus_on() -> bool { true }

fn default_hull_radius() -> f64 {
    0.72
}
fn default_hull_z_min() -> f64 {
    -1.10
}
fn default_hull_z_max() -> f64 {
    2.05
}

#[derive(Clone, Copy, Debug)]
pub struct EpsStepInput {
    pub sun_dir_body: [f64; 3],
    pub eclipse_vis: f64,
    pub array_temp_k: f64,
    pub battery_temp_k: f64,
    pub heater_demand_w: f64,
    pub cryocooler_demand_w: f64,
    pub comms_mode: CommsTxMode,
    pub alt_agl_m: f64,
    pub active_rcs_count: usize,
    pub main_thrusting: bool,
    pub gimbal_activity: f64,
    pub met_s: f64,
}

impl EpsState {
    pub fn from_spec(spec: &VehicleSpec) -> Self {
        // Nova-C fixed 3-panel body-mounted solar array totaling ~420 W peak at 1 AU.
        // Main top-angled & dorsal panels oriented toward +Y_body (dorsal) and canted side faces
        // so sunlit orbits capture strong solar flux while attitude changes modulate cos(theta).
        let peak_area_eff = spec.solar_peak_w / SOLAR_CONSTANT_W_M2;
        let panels = vec![
            SolarPanelSpec {
                id: "sp_dorsal_main".to_owned(),
                area_m2: (peak_area_eff * 0.58) / 0.295,
                efficiency: 0.295,
                normal_body: [0.0, 0.94, 0.34],
                self_shadow_factor: 0.98,
                pos_body_m: [0.0, 0.028, 2.053],
                sun_tracking: false,
            },
            SolarPanelSpec {
                id: "sp_starboard_cant".to_owned(),
                area_m2: (peak_area_eff * 0.21) / 0.295,
                efficiency: 0.295,
                normal_body: [0.76, 0.55, 0.34],
                self_shadow_factor: 0.95,
                pos_body_m: [0.585, 0.307, 0.286],
                sun_tracking: false,
            },
            SolarPanelSpec {
                id: "sp_port_cant".to_owned(),
                area_m2: (peak_area_eff * 0.21) / 0.295,
                efficiency: 0.295,
                normal_body: [-0.76, 0.55, 0.34],
                self_shadow_factor: 0.95,
                pos_body_m: [-0.585, 0.306, 0.286],
                sun_tracking: false,
            },
        ];

        let mut breakers = BTreeMap::new();
        for b in PowerBranchId::ALL {
            breakers.insert(b, BreakerState::default());
        }

        Self {
            generators: vec![PowerGeneratorKind::SolarArray {
                panels,
                sun_tracking: false,
                radiation_degradation_eta: 0.992,
            }],
            battery: BatteryPack::from_spec(spec),
            breakers,
            solar_w: 0.0,
            generator_w: 0.0,
            total_load_w: 0.0,
            net_w: 0.0,
            eclipse_vis: 1.0,
            avionics_safe_mode: false,
            bus_blackout: false,
            load_shed_active: false,
            payload_power_w: spec.payload_default_w,
            time_to_empty_s: None,
            time_to_full_s: None,
            rcs_actuation_w: 0.0,
            tvc_actuation_w: 0.0,
            waste_heat_avionics_w: 80.0,
            panel_telemetry: Vec::new(),
            dust_coating_frac: 0.0,
            hull_radius_m: 0.72,
            hull_center_xy_m: [0.0, 0.031],
            hull_z_min_m: -1.10,
            hull_z_max_m: 2.05,
            extra_avionics_load_w: 0.0,
            bus_a_voltage_v: 28.0,
            bus_b_voltage_v: 28.0,
            bus_a_online: true,
            bus_b_online: true,
            bus_tie_closed: true,
        }
    }

    pub fn from_craft(pkg: &crate::craft::CraftPackage) -> Self {
        let spec = pkg.to_vehicle_spec();
        let mut s = Self::from_spec(&spec);
        let panels: Vec<SolarPanelSpec> = pkg
            .systems
            .solar_panels
            .iter()
            .map(|p| {
                let n = p.normal_body;
                let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt().max(1e-9);
                SolarPanelSpec {
                    id: p.id.clone(),
                    area_m2: p.area_m2,
                    efficiency: p.efficiency,
                    normal_body: [n[0] / len, n[1] / len, n[2] / len],
                    self_shadow_factor: p.self_shadow_factor.clamp(0.0, 1.0),
                    pos_body_m: p.pos_body_m,
                    sun_tracking: p.sun_tracking,
                }
            })
            .collect();
        let any_tracking = panels.iter().any(|p| p.sun_tracking);
        let mut generators = vec![PowerGeneratorKind::SolarArray {
            panels,
            sun_tracking: any_tracking,
            radiation_degradation_eta: 0.992,
        }];
        for src in &pkg.systems.power_sources {
            match src {
                crate::craft::PowerSourceDef::FuelCell {
                    max_electric_w,
                    fuel_resource,
                    oxidizer_kg_per_kwh,
                    fuel_kg_per_kwh,
                    efficiency,
                    enabled,
                    ..
                } => generators.push(PowerGeneratorKind::FuelCell {
                    max_electric_w: *max_electric_w,
                    fuel_resource: *fuel_resource,
                    oxidizer_kg_per_kwh: *oxidizer_kg_per_kwh,
                    fuel_kg_per_kwh: *fuel_kg_per_kwh,
                    efficiency: *efficiency,
                    enabled: *enabled,
                }),
                crate::craft::PowerSourceDef::Rtg {
                    base_electric_w,
                    thermal_w,
                    half_life_yr,
                    ..
                } => generators.push(PowerGeneratorKind::Rtg {
                    base_electric_w: *base_electric_w,
                    thermal_w: *thermal_w,
                    half_life_yr: *half_life_yr,
                }),
            }
        }
        s.generators = generators;
        s.hull_radius_m = pkg.manifest.hull_cylinder_radius_m;
        s.hull_center_xy_m = pkg.manifest.hull_center_xy_body_m;
        s.hull_z_min_m = pkg.manifest.hull_z_min_m;
        s.hull_z_max_m = pkg.manifest.hull_z_max_m;
        s
    }

    pub fn branch_powered(&self, id: PowerBranchId) -> bool {
        if self.bus_blackout && id != PowerBranchId::Avionics {
            return false;
        }
        self.breakers
            .get(&id)
            .map(|b| b.closed && !b.auto_shed)
            .unwrap_or(false)
    }

    pub fn set_breaker_closed(&mut self, id: PowerBranchId, closed: bool) {
        if id == PowerBranchId::BusTie {
            self.bus_tie_closed = closed;
        }
        let entry = self.breakers.entry(id).or_default();
        entry.closed = closed;
        if closed {
            entry.auto_shed = false;
        }
    }

    /// Attempt to reset a tripped electronic breaker. Refuses to reset a blown one-shot pyro/glass fuse.
    pub fn reset_breaker(&mut self, id: PowerBranchId) -> bool {
        if let Some(st) = self.breakers.get_mut(&id) {
            if st.is_one_shot_fuse && st.fuse == FuseState::Blown {
                return false;
            }
            st.fuse = FuseState::Intact;
            st.closed = true;
            st.auto_shed = false;
            return true;
        }
        false
    }

    pub fn bus_power_level(&self) -> f32 {
        if self.bus_blackout {
            0.0
        } else if self.avionics_safe_mode || self.battery.bus_voltage_v < 24.4 {
            0.35
        } else if self.load_shed_active {
            0.65
        } else {
            1.0
        }
    }

    /// Simplified ray-vs-hull-cylinder self-shadow check returning transmission in `[0.25, 1.0]`.
    pub fn ray_hits_hull_cylinder(
        origin_body: [f64; 3],
        dir_body: [f64; 3],
        center_xy: [f64; 2],
        radius_m: f64,
        z_min_m: f64,
        z_max_m: f64,
    ) -> bool {
        let ox = origin_body[0] - center_xy[0];
        let oy = origin_body[1] - center_xy[1];
        let dx = dir_body[0];
        let dy = dir_body[1];
        let a = dx * dx + dy * dy;
        if a < 1e-8 {
            return false;
        }
        // Offset origin slightly outward along dir to avoid self-intersection on flush panels.
        let r_shrunk = (radius_m * 0.88).max(0.05);
        let b = 2.0 * (ox * dx + oy * dy);
        let c = ox * ox + oy * oy - r_shrunk * r_shrunk;
        let disc = b * b - 4.0 * a * c;
        if disc <= 0.0 {
            return false;
        }
        let sqrt_d = disc.sqrt();
        for t in [(-b - sqrt_d) / (2.0 * a), (-b + sqrt_d) / (2.0 * a)] {
            if t > 0.14 {
                let z = origin_body[2] + t * dir_body[2];
                if z >= z_min_m && z <= z_max_m {
                    return true;
                }
            }
        }
        false
    }

    pub fn step(&mut self, dt_s: f64, preset: RealismPreset, inp: EpsStepInput) {
        self.eclipse_vis = inp.eclipse_vis.clamp(0.0, 1.0);
        self.battery.temp_k = inp.battery_temp_k;

        // Plume impingement dust coating when main engine fires within 20 m of regolith.
        if dt_s > 0.0
            && inp.main_thrusting
            && inp.alt_agl_m < 20.0
            && !matches!(preset, RealismPreset::Simplified)
        {
            let prox = ((20.0 - inp.alt_agl_m.max(0.0)) / 20.0).powi(2);
            self.dust_coating_frac = (self.dust_coating_frac + 0.008 * prox * dt_s).clamp(0.0, 0.35);
        }

        let sn = (inp.sun_dir_body[0] * inp.sun_dir_body[0]
            + inp.sun_dir_body[1] * inp.sun_dir_body[1]
            + inp.sun_dir_body[2] * inp.sun_dir_body[2])
            .sqrt()
            .max(1e-9);
        let s_hat = [
            inp.sun_dir_body[0] / sn,
            inp.sun_dir_body[1] / sn,
            inp.sun_dir_body[2] / sn,
        ];
        let temp_eta = (1.0 - 0.0042 * (inp.array_temp_k - 298.15)).clamp(0.65, 1.15);
        let dust_mult = (1.0 - self.dust_coating_frac).clamp(0.60, 1.0);

        // 1. Compute live solar (per-panel geometry + hull self-shadow + dust) & secondary generator output
        let mut solar_w = 0.0;
        let mut gen_other_w = 0.0;
        self.panel_telemetry.clear();
        for g in &mut self.generators {
            match g {
                PowerGeneratorKind::SolarArray {
                    panels,
                    sun_tracking,
                    radiation_degradation_eta,
                } => {
                    if dt_s > 0.0 && !matches!(preset, RealismPreset::Simplified) {
                        let deg = (0.015 / (365.25 * 86_400.0)) * dt_s;
                        *radiation_degradation_eta = (*radiation_degradation_eta - deg).max(0.65);
                    }
                    let rad_eta = radiation_degradation_eta.clamp(0.2, 1.0);
                    for p in panels.iter() {
                        let track = *sun_tracking || p.sun_tracking;
                        let cos_theta = if track {
                            1.0
                        } else {
                            (p.normal_body[0] * s_hat[0]
                                + p.normal_body[1] * s_hat[1]
                                + p.normal_body[2] * s_hat[2])
                                .max(0.0)
                        };
                        let shadowed = !track
                            && cos_theta > 0.01
                            && Self::ray_hits_hull_cylinder(
                                p.pos_body_m,
                                s_hat,
                                self.hull_center_xy_m,
                                self.hull_radius_m,
                                self.hull_z_min_m,
                                self.hull_z_max_m,
                            );
                        let shadow_mult = if shadowed {
                            0.25 * p.self_shadow_factor
                        } else {
                            p.self_shadow_factor
                        };
                        let pw = if self.eclipse_vis <= 1e-4 {
                            0.0
                        } else {
                            SOLAR_CONSTANT_W_M2
                                * p.area_m2
                                * p.efficiency
                                * cos_theta
                                * self.eclipse_vis
                                * shadow_mult
                                * temp_eta
                                * rad_eta
                                * dust_mult
                        };
                        solar_w += pw;
                        self.panel_telemetry.push(SolarPanelTelemetry {
                            id: p.id.clone(),
                            area_m2: p.area_m2,
                            sun_tracking: track,
                            cos_theta,
                            self_shadow_frac: if shadowed { 0.75 } else { 1.0 - p.self_shadow_factor },
                            dust_loss_frac: self.dust_coating_frac,
                            power_w: pw,
                            temp_k: inp.array_temp_k,
                        });
                    }
                }
                other => {
                    gen_other_w += other.electrical_output_w(
                        inp.sun_dir_body,
                        self.eclipse_vis,
                        inp.array_temp_k,
                        inp.met_s,
                    );
                }
            }
        }
        self.solar_w = solar_w;
        self.generator_w = solar_w + gen_other_w;

        // Simplified mode keeps bus healthy and battery charged.
        if matches!(preset, RealismPreset::Simplified) {
            self.bus_blackout = false;
            self.avionics_safe_mode = false;
            self.load_shed_active = false;
            self.battery.soc = 0.95;
            for b in self.breakers.values_mut() {
                b.auto_shed = false;
            }
            self.battery.update_electrical_model(0.0);
            self.total_load_w = 95.0;
            self.net_w = (self.generator_w - self.total_load_w).max(0.0);
            self.time_to_empty_s = None;
            self.time_to_full_s = None;
            self.waste_heat_avionics_w = 75.0;
            return;
        }

        // 2. Priority load shedding / recovery
        let low_bus = self.battery.soc < 0.14 || self.battery.bus_voltage_v < 24.6;
        let healthy_bus = self.battery.soc > 0.22 && self.generator_w > 40.0;
        let shed_order = [
            PowerBranchId::Payload,
            PowerBranchId::Cryocooler,
            PowerBranchId::NavTrn,
            PowerBranchId::Heaters,
        ];
        if low_bus && !matches!(preset, RealismPreset::Simplified) {
            self.load_shed_active = true;
            // Shed progressively based on SoC depth.
            let n_shed = if self.battery.soc < 0.04 {
                4
            } else if self.battery.soc < 0.07 {
                3
            } else if self.battery.soc < 0.10 {
                2
            } else {
                1
            };
            for (idx, &br) in shed_order.iter().enumerate() {
                if let Some(st) = self.breakers.get_mut(&br) {
                    st.auto_shed = idx < n_shed;
                }
            }
            self.avionics_safe_mode = self.battery.soc < 0.04;
        } else if healthy_bus {
            self.load_shed_active = false;
            self.avionics_safe_mode = false;
            for st in self.breakers.values_mut() {
                st.auto_shed = false;
            }
        }

        // 3. Per-branch live dynamic load computation
        let rcs_w = inp.active_rcs_count as f64 * 18.0;
        let tvc_w = if inp.main_thrusting {
            35.0 + 110.0 * inp.gimbal_activity.clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.rcs_actuation_w = rcs_w;
        self.tvc_actuation_w = tvc_w;

        let avn_w = if self.avionics_safe_mode {
            32.0
        } else {
            80.0 + rcs_w + tvc_w + self.extra_avionics_load_w.max(0.0)
        };
        let trn_w = if inp.alt_agl_m < 15_000.0 { 65.0 } else { 8.0 };
        let com_w = if self.load_shed_active && inp.comms_mode == CommsTxMode::HighRateTx {
            CommsTxMode::LowRateTx.power_w()
        } else {
            inp.comms_mode.power_w()
        };
        let htr_w = inp.heater_demand_w.max(0.0);
        let cry_w = inp.cryocooler_demand_w.max(0.0);
        let pay_w = self.payload_power_w.max(0.0);

        let loads = [
            (PowerBranchId::Avionics, avn_w),
            (PowerBranchId::Heaters, htr_w),
            (PowerBranchId::NavTrn, trn_w),
            (PowerBranchId::Comms, com_w),
            (PowerBranchId::Cryocooler, cry_w),
            (PowerBranchId::Payload, pay_w),
            (PowerBranchId::BusTie, 0.0),
        ];

        let mut total_load = 0.0;
        let v_bus_nom = self.battery.bus_voltage_v.max(18.0);
        let solar_thaw = self.generator_w >= 65.0 && self.battery.cold_charge_lockout;
        for (id, w) in loads {
            if let Some(st) = self.breakers.get_mut(&id) {
                let fuse_ok = st.fuse == FuseState::Intact;
                let on = fuse_ok
                    && ((st.closed && !st.auto_shed && (!self.bus_blackout || id == PowerBranchId::Avionics))
                        || (solar_thaw && id == PowerBranchId::Heaters && st.closed));
                let draw_w = if on {
                    if self.bus_blackout && id == PowerBranchId::Avionics {
                        w.min(18.0)
                    } else {
                        w
                    }
                } else {
                    0.0
                };
                let i_branch = draw_w / v_bus_nom;
                st.harness_v_drop_v = i_branch * st.harness_resistance_ohm;
                st.harness_loss_w = i_branch * i_branch * st.harness_resistance_ohm;
                st.load_w = draw_w;
                total_load += draw_w + st.harness_loss_w;
            }
        }
        self.total_load_w = total_load;
        self.waste_heat_avionics_w = (if self.avionics_safe_mode { 28.0 } else { 62.0 })
            + self.breakers.get(&PowerBranchId::Comms).map(|b| b.load_w * 0.65).unwrap_or(0.0)
            + self.breakers.get(&PowerBranchId::NavTrn).map(|b| b.load_w * 0.80).unwrap_or(0.0);

        // 4. Net power & battery SoC integration (stable across 200 Hz and 1000x / 28-day soak)
        let net_w = self.generator_w - self.total_load_w;
        self.net_w = net_w;
        let cap_wh = self.battery.effective_capacity_wh().max(1.0);

        self.battery.cold_charge_lockout = self.battery.temp_k < 273.15;
        if dt_s > 0.0 {
            let max_chg_w = cap_wh * self.battery.max_charge_c;
            let max_dis_w = cap_wh * self.battery.max_discharge_c;
            let mut d_wh = if net_w >= 0.0 {
                if self.battery.cold_charge_lockout && !self.battery.cold_charge_inhibit_override && matches!(preset, RealismPreset::Realistic) {
                    0.0
                } else {
                    net_w.min(max_chg_w) * self.battery.coulombic_eff * (dt_s / 3_600.0)
                }
            } else {
                let eff_dis_w = (-net_w).min(max_dis_w);
                -(eff_dis_w / self.battery.coulombic_eff) * (dt_s / 3_600.0)
            };

            let new_wh = (self.battery.soc * cap_wh + d_wh).clamp(0.0, cap_wh);
            d_wh = new_wh - self.battery.soc * cap_wh;
            if d_wh > 0.0 && self.battery.temp_k < 273.15 {
                // Charging below 0 C triggers lithium-plating degradation in BMS solver
                self.battery.plating_degradation_count =
                    self.battery.plating_degradation_count.saturating_add(1);
                self.battery.equivalent_cycles += 0.25;
            } else if d_wh < 0.0 {
                self.battery.equivalent_cycles += (-d_wh) / cap_wh;
            }
            self.battery.soc = (new_wh / cap_wh).clamp(0.0, 1.0);
        }

        // 5. Blackout latch & solar recovery hysteresis
        if self.battery.soc <= 0.002 && self.generator_w < 32.0 {
            self.bus_blackout = true;
            self.avionics_safe_mode = true;
        } else if self.bus_blackout && (self.battery.soc >= 0.05 || self.generator_w >= 55.0) {
            self.bus_blackout = false;
        }

        self.battery.update_electrical_model_dt(net_w, dt_s);
        // Update diode-ORed redundant Bus A / Bus B rails
        let v_pack = self.battery.bus_voltage_v;
        let diode_drop = 0.35;
        let tie_on = self.bus_tie_closed
            && self
                .breakers
                .get(&PowerBranchId::BusTie)
                .map(|b| b.closed && b.fuse == FuseState::Intact)
                .unwrap_or(true);
        self.bus_a_voltage_v = if self.bus_a_online {
            v_pack
        } else if self.bus_b_online && tie_on {
            (v_pack - diode_drop).max(0.0)
        } else {
            0.0
        };
        self.bus_b_voltage_v = if self.bus_b_online {
            v_pack
        } else if self.bus_a_online && tie_on {
            (v_pack - diode_drop).max(0.0)
        } else {
            0.0
        };

        // 6. Time-to-empty / time-to-full estimates
        let stored_wh = self.battery.stored_wh();
        if net_w < -0.5 {
            self.time_to_empty_s = Some((stored_wh / (-net_w)) * 3_600.0);
            self.time_to_full_s = None;
        } else if net_w > 0.5 && self.battery.soc < 0.999 {
            self.time_to_empty_s = None;
            self.time_to_full_s = Some(((cap_wh - stored_wh).max(0.0) / net_w) * 3_600.0);
        } else {
            self.time_to_empty_s = None;
            self.time_to_full_s = None;
        }
    }
}
