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
}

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
        };
        b.update_electrical_model(0.0);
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

    fn update_electrical_model(&mut self, net_power_w: f64) {
        let s = self.soc.clamp(0.0, 1.0);
        // 7S Li-ion pack: ~22.8 V empty -> 29.4 V full
        let t_corr = ((self.temp_k - 285.0) * 0.012).clamp(-0.8, 0.3);
        self.v_oc_v = (22.8 + 5.8 * s + 0.8 * s * s + t_corr).clamp(20.0, 29.8);
        let str_n = self.strings_active.max(1) as f64;
        let cold_mult = (1.0 + ((285.0 - self.temp_k).max(0.0) / 18.0).powf(1.5)).min(5.0);
        let soc_mult = if s < 0.15 { 1.0 + (0.15 - s) * 8.0 } else { 1.0 };
        self.r_int_ohm = (0.21 / str_n) * cold_mult * soc_mult;
        self.cold_charge_lockout = self.temp_k < 273.15;

        // Solve V_bus * I = -net_power_w (positive I = discharging)
        let p_dis = -net_power_w;
        let disc = (self.v_oc_v * self.v_oc_v - 4.0 * self.r_int_ohm * p_dis).max(1.0);
        let v_bus = 0.5 * (self.v_oc_v + disc.sqrt());
        let i_a = p_dis / v_bus.max(1.0);
        self.current_a = i_a;
        self.bus_voltage_v = (self.v_oc_v - i_a * self.r_int_ohm).clamp(18.0, 30.2);
        self.joule_heat_w = (i_a * i_a * self.r_int_ohm).clamp(0.0, 180.0);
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

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct BreakerState {
    pub closed: bool,
    pub auto_shed: bool,
    pub load_w: f64,
}

impl Default for BreakerState {
    fn default() -> Self {
        Self {
            closed: true,
            auto_shed: false,
            load_w: 0.0,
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
            },
            SolarPanelSpec {
                id: "sp_starboard_cant".to_owned(),
                area_m2: (peak_area_eff * 0.21) / 0.295,
                efficiency: 0.295,
                normal_body: [0.76, 0.55, 0.34],
                self_shadow_factor: 0.95,
            },
            SolarPanelSpec {
                id: "sp_port_cant".to_owned(),
                area_m2: (peak_area_eff * 0.21) / 0.295,
                efficiency: 0.295,
                normal_body: [-0.76, 0.55, 0.34],
                self_shadow_factor: 0.95,
            },
        ];

        let mut breakers = BTreeMap::new();
        for b in PowerBranchId::ALL {
            breakers.insert(
                b,
                BreakerState {
                    closed: true,
                    auto_shed: false,
                    load_w: 0.0,
                },
            );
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
        }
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
        let entry = self.breakers.entry(id).or_default();
        entry.closed = closed;
        if closed {
            entry.auto_shed = false;
        }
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

    pub fn step(&mut self, dt_s: f64, preset: RealismPreset, inp: EpsStepInput) {
        self.eclipse_vis = inp.eclipse_vis.clamp(0.0, 1.0);
        self.battery.temp_k = inp.battery_temp_k;

        // 1. Compute live solar & secondary generator output
        let mut solar_w = 0.0;
        let mut gen_other_w = 0.0;
        for g in &mut self.generators {
            if let PowerGeneratorKind::SolarArray {
                radiation_degradation_eta,
                ..
            } = g
            {
                if dt_s > 0.0 && !matches!(preset, RealismPreset::Simplified) {
                    // Slow radiation/micrometeoroid degradation (~1.5%/yr)
                    let deg = (0.015 / (365.25 * 86_400.0)) * dt_s;
                    *radiation_degradation_eta = (*radiation_degradation_eta - deg).max(0.65);
                }
            }
            let pw = g.electrical_output_w(inp.sun_dir_body, self.eclipse_vis, inp.array_temp_k, inp.met_s);
            if matches!(g, PowerGeneratorKind::SolarArray { .. }) {
                solar_w += pw;
            } else {
                gen_other_w += pw;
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
            80.0 + rcs_w + tvc_w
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
        let solar_thaw = self.generator_w >= 65.0 && self.battery.cold_charge_lockout;
        for (id, w) in loads {
            if let Some(st) = self.breakers.get_mut(&id) {
                let on = (st.closed && !st.auto_shed && (!self.bus_blackout || id == PowerBranchId::Avionics))
                    || (solar_thaw && id == PowerBranchId::Heaters && st.closed);
                st.load_w = if on {
                    if self.bus_blackout && id == PowerBranchId::Avionics {
                        w.min(18.0)
                    } else {
                        w
                    }
                } else {
                    0.0
                };
                total_load += st.load_w;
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

        if dt_s > 0.0 {
            let max_chg_w = cap_wh * self.battery.max_charge_c;
            let max_dis_w = cap_wh * self.battery.max_discharge_c;
            let mut d_wh = if net_w >= 0.0 {
                if self.battery.cold_charge_lockout && matches!(preset, RealismPreset::Realistic) {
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
            if d_wh < 0.0 {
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

        self.battery.update_electrical_model(net_w);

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
