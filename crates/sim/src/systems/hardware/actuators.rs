//! Flat SoA motor, actuator, solenoid, and H-bridge driver physics (1 kHz electrical/PWM substeps).
//!
//! Models `K_e` back-EMF, `K_t` torque constant, copper `R_w(T)` (+0.39%/K) & `L_w`,
//! H-bridge / MOSFET `R_ds(on)` conduction + switching loss into linked thermal nodes,
//! PWM duty cycle (including peak-and-hold RCS solenoids), gearbox ratio/efficiency/backlash/stiction,
//! optical/resolver/Hall encoder resolution & slip, limit switches, `I^2 t` stall foldback,
//! and realistic driver faults (FET short, open-phase, thermal trip, encoder slip, jammed gear).

use serde::{Deserialize, Serialize};

use super::faults::{HardwareAnomalyCode, HardwareAnomalyQueue};
use super::schema::{parse_thermal_node_idx, ActuatorDef, ActuatorKind, EncoderKind};

pub const FAULT_FET_SHORT: u16 = 1 << 0;
pub const FAULT_OPEN_PHASE: u16 = 1 << 1;
pub const FAULT_THERMAL_TRIP: u16 = 1 << 2;
pub const FAULT_ENCODER_SLIP: u16 = 1 << 3;
pub const FAULT_JAMMED_GEAR: u16 = 1 << 4;
pub const FAULT_SHORT_GND: u16 = 1 << 5;
pub const FAULT_OPEN_CIRCUIT: u16 = 1 << 6;

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ActuatorsSoa {
    pub ids: Vec<String>,
    pub kind: Vec<ActuatorKind>,
    pub k_e: Vec<f64>,
    pub k_t: Vec<f64>,
    pub r_w_20c: Vec<f64>,
    pub l_w: Vec<f64>,
    pub temp_coeff: Vec<f64>,
    pub r_ds_on: Vec<f64>,
    pub f_sw_hz: Vec<f64>,
    pub e_sw_j: Vec<f64>,
    pub gear_ratio: Vec<f64>,
    pub gear_eff: Vec<f64>,
    pub backlash_rad: Vec<f64>,
    pub stiction_nm: Vec<f64>,
    pub inertia: Vec<f64>,
    pub limit_min_rad: Vec<f64>,
    pub limit_max_rad: Vec<f64>,
    pub i_nom_a: Vec<f64>,
    pub i2t_limit: Vec<f64>,
    pub hold_duty: Vec<f64>,
    pub pull_in_s: Vec<f64>,
    pub encoder_kind: Vec<EncoderKind>,
    pub encoder_bits: Vec<u8>,
    pub driver_trip_temp_k: Vec<f64>,
    pub rail_idx: Vec<i16>,
    pub sspc_idx: Vec<i16>,
    pub bus_idx: Vec<i16>,
    pub thermal_node_idx: Vec<u8>,

    // Live states (updated in-place with zero heap allocations)
    pub cmd_pos_rad: Vec<f64>,
    pub cmd_active: Vec<bool>,
    pub pwm_duty: Vec<f64>,
    pub pull_in_elapsed_s: Vec<f64>,
    pub current_a: Vec<f64>,
    pub back_emf_v: Vec<f64>,
    pub r_w_live_ohm: Vec<f64>,
    pub i2t_accum: Vec<f64>,
    pub i2t_foldback_scale: Vec<f64>,
    pub pos_rad: Vec<f64>,
    pub vel_rad_s: Vec<f64>,
    pub backlash_play_rad: Vec<f64>,
    pub limit_min_hit: Vec<bool>,
    pub limit_max_hit: Vec<bool>,
    pub encoder_pos_rad: Vec<f64>,
    pub encoder_slip_rad: Vec<f64>,
    pub driver_temp_k: Vec<f64>,
    pub coil_temp_k: Vec<f64>,
    pub driver_heat_w: Vec<f64>,
    pub coil_heat_w: Vec<f64>,
    pub fault_flags: Vec<u16>,
    pub emi_di_dt_a_s: Vec<f64>,
}

impl ActuatorsSoa {
    pub fn compile(
        defs: &[ActuatorDef],
        find_rail: impl Fn(Option<&str>) -> i16,
        find_sspc: impl Fn(Option<&str>) -> i16,
        find_bus: impl Fn(Option<&str>) -> i16,
    ) -> Self {
        let n = defs.len();
        let mut s = Self::default();
        s.ids.reserve(n);
        for d in defs {
            s.ids.push(d.id.clone());
            s.kind.push(d.kind);
            s.k_e.push(d.k_e_v_s_rad.max(1e-4));
            s.k_t.push(d.k_t_nm_a.max(1e-4));
            s.r_w_20c.push(d.r_w_20c_ohm.max(0.05));
            s.l_w.push(d.l_w_h.max(1e-5));
            s.temp_coeff.push(d.temp_coeff_per_k);
            s.r_ds_on.push(d.r_ds_on_ohm.max(0.001));
            s.f_sw_hz.push(d.f_sw_hz.max(100.0));
            s.e_sw_j.push(d.e_sw_j.max(0.0));
            s.gear_ratio.push(d.gear_ratio.max(1.0));
            s.gear_eff.push(d.gear_eff.clamp(0.1, 1.0));
            s.backlash_rad.push(d.backlash_rad.max(0.0));
            s.stiction_nm.push(d.stiction_nm.max(0.0));
            s.inertia.push(d.inertia_kg_m2.max(1e-6));
            s.limit_min_rad.push(d.limit_min_rad);
            s.limit_max_rad.push(d.limit_max_rad);
            s.i_nom_a.push(d.i_nom_a.max(0.1));
            s.i2t_limit.push(d.i2t_limit_a2s.max(0.1));
            s.hold_duty.push(d.hold_duty.clamp(0.05, 1.0));
            s.pull_in_s.push(d.pull_in_s.max(0.001));
            s.encoder_kind.push(d.encoder_kind);
            s.encoder_bits.push(d.encoder_bits.clamp(6, 20));
            s.driver_trip_temp_k.push(d.driver_trip_temp_k.max(320.0));
            s.rail_idx.push(find_rail(d.rail_id.as_deref()));
            s.sspc_idx.push(find_sspc(d.sspc_id.as_deref()));
            s.bus_idx.push(find_bus(d.bus_id.as_deref()));
            s.thermal_node_idx.push(parse_thermal_node_idx(&d.thermal_node));

            s.cmd_pos_rad.push(0.0);
            s.cmd_active.push(false);
            s.pwm_duty.push(0.0);
            s.pull_in_elapsed_s.push(0.0);
            s.current_a.push(0.0);
            s.back_emf_v.push(0.0);
            s.r_w_live_ohm.push(d.r_w_20c_ohm.max(0.05));
            s.i2t_accum.push(0.0);
            s.i2t_foldback_scale.push(1.0);
            s.pos_rad.push(0.0);
            s.vel_rad_s.push(0.0);
            s.backlash_play_rad.push(0.0);
            s.limit_min_hit.push(false);
            s.limit_max_hit.push(false);
            s.encoder_pos_rad.push(0.0);
            s.encoder_slip_rad.push(0.0);
            s.driver_temp_k.push(293.15);
            s.coil_temp_k.push(293.15);
            s.driver_heat_w.push(0.0);
            s.coil_heat_w.push(0.0);
            s.fault_flags.push(0);
            s.emi_di_dt_a_s.push(0.0);
        }
        s
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.ids.len()
    }

    /// 1 kHz (or average-mode) electrical/PWM/coil + mechanical substep. Zero heap allocations.
    pub fn step_substep(
        &mut self,
        dt_s: f64,
        main_bus_v: f64,
        rail_v: &[f64],
        rail_pgood: &[bool],
        sspc_closed: &[bool],
        thermal_node_temps_k: &[f64; 12],
        node_heat_out_w: &mut [f64; 12],
        anomalies: &mut HardwareAnomalyQueue,
    ) {
        let n = self.ids.len();
        if n == 0 || dt_s <= 0.0 {
            return;
        }
        for i in 0..n {
            let flags = self.fault_flags[i];
            let ridx = self.rail_idx[i];
            let v_supply = if ridx >= 0 && (ridx as usize) < rail_v.len() {
                if rail_pgood[ridx as usize] {
                    rail_v[ridx as usize]
                } else {
                    0.0
                }
            } else {
                main_bus_v
            };
            let sidx = self.sspc_idx[i];
            let sspc_ok = if sidx >= 0 && (sidx as usize) < sspc_closed.len() {
                sspc_closed[sidx as usize]
            } else {
                true
            };
            let tnode = (self.thermal_node_idx[i] as usize).min(11);
            let amb_t = thermal_node_temps_k[tnode].clamp(50.0, 600.0);

            // Copper winding resistance R_w(T) = R_20 * (1 + alpha * (T - 293.15))
            let r_w = (self.r_w_20c[i] * (1.0 + self.temp_coeff[i] * (self.coil_temp_k[i] - 293.15)))
                .max(0.05);
            self.r_w_live_ohm[i] = r_w;

            let mut thermal_trip = (flags & FAULT_THERMAL_TRIP) != 0
                || self.driver_temp_k[i] >= self.driver_trip_temp_k[i];
            if thermal_trip && (flags & FAULT_THERMAL_TRIP) == 0 {
                self.fault_flags[i] |= FAULT_THERMAL_TRIP;
                anomalies.push(HardwareAnomalyCode::ActuatorDriverTrip, i as u16);
            }
            if !thermal_trip && self.driver_temp_k[i] < self.driver_trip_temp_k[i] - 10.0 {
                thermal_trip = false;
            }

            let open_ckt = (flags & (FAULT_OPEN_CIRCUIT | FAULT_OPEN_PHASE)) != 0;
            let fet_short = (flags & FAULT_FET_SHORT) != 0;
            let short_gnd = (flags & FAULT_SHORT_GND) != 0;
            let jammed = (flags & FAULT_JAMMED_GEAR) != 0;

            let prev_i = self.current_a[i];

            // Compute commanded PWM duty cycle
            let raw_duty = if !sspc_ok || v_supply < 1.0 || thermal_trip {
                0.0
            } else if fet_short || short_gnd {
                1.0
            } else if self.kind[i] == ActuatorKind::RcsSolenoid {
                if self.cmd_active[i] {
                    self.pull_in_elapsed_s[i] += dt_s;
                    if self.pull_in_elapsed_s[i] < self.pull_in_s[i] {
                        1.0
                    } else {
                        self.hold_duty[i]
                    }
                } else {
                    self.pull_in_elapsed_s[i] = 0.0;
                    0.0
                }
            } else {
                // Proportional position/velocity servo loop driving H-bridge PWM duty
                let err = self.cmd_pos_rad[i] - self.pos_rad[i];
                let kp = match self.kind[i] {
                    ActuatorKind::RwBldc => 0.8,
                    ActuatorKind::TvcEma => 14.0,
                    _ => 6.0,
                };
                let kd = 0.25;
                let u = (kp * err - kd * self.vel_rad_s[i]).clamp(-1.0, 1.0);
                if u.abs() < 1e-4 && !self.cmd_active[i] {
                    0.0
                } else {
                    u
                }
            };

            // Apply I^2 t stall foldback
            let duty = (raw_duty * self.i2t_foldback_scale[i]).clamp(-1.0, 1.0);
            self.pwm_duty[i] = duty;

            // Motor back-EMF: E = K_e * omega_motor (omega_motor = omega_out * gear_ratio)
            let omega_motor = self.vel_rad_s[i] * self.gear_ratio[i];
            let back_emf = if self.kind[i] == ActuatorKind::RcsSolenoid {
                0.0
            } else {
                self.k_e[i] * omega_motor
            };
            self.back_emf_v[i] = back_emf;

            // Exact exponential RL update: L di/dt + R_tot * i = V_eff - E
            let r_eff = if short_gnd {
                (self.r_ds_on[i] * 2.0 + 0.05).max(0.05)
            } else if fet_short {
                (self.r_ds_on[i] + r_w * 0.25).max(0.08)
            } else {
                r_w + 2.0 * self.r_ds_on[i]
            };

            let target_i = if open_ckt || !sspc_ok || v_supply < 1.0 || thermal_trip {
                0.0
            } else if fet_short || short_gnd {
                anomalies.push(HardwareAnomalyCode::ActuatorFetShort, i as u16);
                (v_supply / r_eff).clamp(-80.0, 80.0)
            } else {
                let v_eff = duty * v_supply;
                ((v_eff - back_emf) / r_eff).clamp(-45.0, 45.0)
            };

            let tau_e = (self.l_w[i] / r_eff).max(1e-5);
            let alpha_e = 1.0 - (-dt_s / tau_e).exp();
            let cur_i = prev_i + alpha_e * (target_i - prev_i);
            self.current_a[i] = cur_i;
            self.emi_di_dt_a_s[i] = ((cur_i - prev_i).abs() / dt_s.max(1e-5))
                + (duty.abs() * cur_i.abs() * self.f_sw_hz[i] * 0.05);

            // I^2 t stall current accumulator & foldback
            let excess_i = (cur_i.abs() - self.i_nom_a[i]).max(0.0);
            if excess_i > 0.0 {
                self.i2t_accum[i] = (self.i2t_accum[i] + excess_i * excess_i * dt_s)
                    .min(self.i2t_limit[i] * 2.0);
            } else {
                // Thermal cool-down decay of I^2 t integrator
                self.i2t_accum[i] = (self.i2t_accum[i] * (-dt_s * 0.5).exp()).max(0.0);
            }
            if self.i2t_accum[i] >= self.i2t_limit[i] {
                self.i2t_foldback_scale[i] = 0.25;
                anomalies.push(HardwareAnomalyCode::ActuatorI2tFoldback, i as u16);
            } else if self.i2t_accum[i] < self.i2t_limit[i] * 0.4 {
                self.i2t_foldback_scale[i] = 1.0;
            }

            // Mechanical torque -> gearbox (ratio, efficiency, stiction, backlash, limit switches)
            if self.kind[i] != ActuatorKind::RcsSolenoid {
                let tau_motor = self.k_t[i] * cur_i;
                let tau_gear_raw = tau_motor * self.gear_ratio[i] * self.gear_eff[i];
                let tau_net = if jammed {
                    0.0
                } else if self.vel_rad_s[i].abs() < 1e-4 && tau_gear_raw.abs() <= self.stiction_nm[i] {
                    0.0
                } else {
                    let sign = if tau_gear_raw >= 0.0 { 1.0 } else { -1.0 };
                    tau_gear_raw - sign * self.stiction_nm[i] * 0.65 - 0.02 * self.vel_rad_s[i]
                };

                let accel = tau_net / self.inertia[i];
                let new_vel = if jammed {
                    0.0
                } else {
                    (self.vel_rad_s[i] + accel * dt_s).clamp(-25.0, 25.0)
                };
                let dpos = new_vel * dt_s;

                // Backlash deadband tracking
                let half_bl = 0.5 * self.backlash_rad[i];
                let mut eff_dpos = dpos;
                if half_bl > 0.0 {
                    let next_play = self.backlash_play_rad[i] + dpos;
                    if next_play > half_bl {
                        eff_dpos = next_play - half_bl;
                        self.backlash_play_rad[i] = half_bl;
                    } else if next_play < -half_bl {
                        eff_dpos = next_play + half_bl;
                        self.backlash_play_rad[i] = -half_bl;
                    } else {
                        eff_dpos = 0.0;
                        self.backlash_play_rad[i] = next_play;
                    }
                }

                let mut new_pos = self.pos_rad[i] + eff_dpos;
                let mut hit_min = false;
                let mut hit_max = false;
                if self.kind[i] != ActuatorKind::RwBldc {
                    if new_pos <= self.limit_min_rad[i] {
                        new_pos = self.limit_min_rad[i];
                        hit_min = true;
                    } else if new_pos >= self.limit_max_rad[i] {
                        new_pos = self.limit_max_rad[i];
                        hit_max = true;
                    }
                }
                self.pos_rad[i] = new_pos;
                self.vel_rad_s[i] = if hit_min || hit_max { 0.0 } else { new_vel };
                self.limit_min_hit[i] = hit_min;
                self.limit_max_hit[i] = hit_max;

                // Quantized encoder reading + encoder slip fault
                let levels = (1u32 << self.encoder_bits[i]) as f64;
                let step_rad = (2.0 * std::f64::consts::PI) / levels;
                let raw_enc = new_pos + self.encoder_slip_rad[i];
                self.encoder_pos_rad[i] = (raw_enc / step_rad).round() * step_rad;
            } else {
                // Solenoid stroke 0..1 proportional to coil current vs pull-in/hold
                let target_pos = if cur_i.abs() > 0.35 { 1.0 } else { 0.0 };
                let alpha_p = 1.0 - (-dt_s * 120.0).exp();
                self.pos_rad[i] += alpha_p * (target_pos - self.pos_rad[i]);
                self.encoder_pos_rad[i] = self.pos_rad[i];
            }

            // H-bridge / MOSFET R_ds(on) conduction + switching loss & winding I^2 R_w(T)
            let i2 = cur_i * cur_i;
            let p_cond = 2.0 * i2 * self.r_ds_on[i];
            let p_sw = self.f_sw_hz[i] * self.e_sw_j[i] * (cur_i.abs() / self.i_nom_a[i]).min(8.0);
            let p_drv = (p_cond + p_sw).clamp(0.0, 400.0);
            let p_coil = (i2 * r_w).clamp(0.0, 400.0);
            self.driver_heat_w[i] = p_drv;
            self.coil_heat_w[i] = p_coil;

            // Local thermal RC nodes (driver die + copper coil) coupled to spacecraft thermal node
            let drv_c = 2.5; // J/K (MOSFET die + pad)
            let drv_g = 0.45; // W/K to chassis
            let dt_drv = ((p_drv - drv_g * (self.driver_temp_k[i] - amb_t)) / drv_c) * dt_s;
            self.driver_temp_k[i] = (self.driver_temp_k[i] + dt_drv).clamp(60.0, 550.0);

            let coil_c = 35.0; // J/K
            let coil_g = 0.65; // W/K
            let dt_coil = ((p_coil - coil_g * (self.coil_temp_k[i] - amb_t)) / coil_c) * dt_s;
            self.coil_temp_k[i] = (self.coil_temp_k[i] + dt_coil).clamp(60.0, 550.0);

            node_heat_out_w[tnode] += p_drv + p_coil;
        }
    }
}
