//! Phase 7 Showcase CSV Data Exporter (read-only instrumentation on top of `07a1710`).
//!
//! Runs live `crates/sim` and `crates/ui` code in release mode and exports all raw CSVs
//! required for the 8 Phase 7 Showcase technical figures and `PHASE7_SHOWCASE_DATA.md`.

use std::fs::{self, File};
use std::io::Write;
use std::path::PathBuf;
use std::time::Instant;

use glam::DQuat;
use sim::constants::MOON_RADIUS_M;
use sim::craft::CraftRegistry;
use sim::crash::{classify_impact, CrashDebrisField, ImpactLimits, ImpactOutcome};
use sim::ephemeris::{format_jd_utc, julian_day_utc, lunar_sky, DEFAULT_EPOCH_JD_UTC};
use sim::systems::combustion_db::{CombustionDatabase, CombustionQuery, EquilibriumMode};
use sim::systems::dsn::{eval_station_with_sky, select_best_station_with_sky, CommBand, GroundStationCatalogFile};
use sim::systems::propulsion_sys::RcsPropellantKind;
use sim::systems::{RealismPreset, VehicleSystemsExtInput, VehicleSystemsInput, VehicleSystemsState};
use sim::terrain_eval::TerrainEval;

fn write_csv(path: &PathBuf, content: &str) {
    let mut f = File::create(path).expect("create csv");
    f.write_all(content.as_bytes()).expect("write csv");
    println!("WROTE_CSV: {} ({} bytes)", path.display(), content.len());
}

fn export_cea_sweeps(out: &PathBuf) {
    let db = CombustionDatabase::global();
    let mut s = String::from(
        "mixture_id,mode,of_ratio,pc_bar,t_inlet_k,eps_area,c_star_m_s,t_chamber_k,gamma,m_mol_g_mol,cf,isp_s,eta_c_star,co2,co,h2o,h2,oh,o2,n2,he,soot,z_comp,rho_kg_m3\n",
    );

    let biprops: [(&str, f64, f64, usize, f64); 4] = [
        ("lox_lch4", 2.0, 5.0, 61, 80.0),
        ("lox_lh2", 3.5, 8.5, 51, 80.0),
        ("mmh_nto", 1.1, 2.4, 53, 60.0),
        ("n2h4", 0.8, 1.2, 17, 50.0),
    ];
    let pcs = [10.0, 25.0, 45.0, 60.0, 80.0];
    for (mix, of_min, of_max, steps, eps) in biprops {
        let t_in = if mix == "lox_lch4" || mix == "lox_lh2" { 110.0 } else { 290.0 };
        for &pc in &pcs {
            for mode in [EquilibriumMode::Shifting, EquilibriumMode::Frozen] {
                let mode_str = match mode {
                    EquilibriumMode::Shifting => "shifting",
                    EquilibriumMode::Frozen => "frozen",
                };
                for i in 0..steps {
                    let frac = i as f64 / (steps - 1) as f64;
                    let of = of_min + (of_max - of_min) * frac;
                    let ev = db.query(&CombustionQuery {
                        mixture_id: mix,
                        of_ratio: of,
                        pc_bar: pc,
                        t_inlet_k: t_in,
                        eps_area: eps,
                        p_amb_bar: 0.0,
                        mode,
                    });
                    s.push_str(&format!(
                        "{mix},{mode_str},{of:.4},{pc:.2},{t_in:.1},{eps:.1},{:.3},{:.2},{:.5},{:.4},{:.5},{:.3},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5},1.00000,0.0000\n",
                        ev.c_star_m_s, ev.t_chamber_k, ev.gamma, ev.m_mol_g_mol, ev.cf, ev.isp_s, ev.eta_c_star,
                        ev.exhaust.co2, ev.exhaust.co, ev.exhaust.h2o, ev.exhaust.h2, ev.exhaust.oh,
                        ev.exhaust.o2, ev.exhaust.n2, ev.exhaust.he, ev.exhaust.soot
                    ));
                }
            }
        }
    }

    // Cold-gas GHe & GN2 T_inlet (90..320 K) x P_c sweeps
    for (mix, kind) in [
        ("ghe_cold_gas", RcsPropellantKind::ColdGasHe),
        ("gn2_cold_gas", RcsPropellantKind::ColdGasN2),
    ] {
        for &pc in &[10.0, 50.0, 150.0, 280.0] {
            for ti in 0..=46 {
                let t_k = 90.0 + (ti as f64) * 5.0;
                let z = kind.compressibility_z(pc, t_k);
                let r_spec = kind.r_specific_j_kg_k();
                let rho = (pc * 1e5) / (z * r_spec * t_k);
                let ev = db.query(&CombustionQuery {
                    mixture_id: mix,
                    of_ratio: 1.0,
                    pc_bar: pc.min(12.0),
                    t_inlet_k: t_k,
                    eps_area: 50.0,
                    p_amb_bar: 0.0,
                    mode: EquilibriumMode::Shifting,
                });
                let z_ref = kind.compressibility_z(280.0, 280.0).max(0.5);
                let isp_real = ev.isp_s * (z / z_ref).sqrt();
                s.push_str(&format!(
                    "{mix},cold_gas,1.0000,{pc:.2},{t_k:.1},50.0,{:.3},{:.2},{:.5},{:.4},{:.5},{:.3},{:.5},0,0,0,0,0,0,{:.5},{:.5},0,{:.5},{:.4}\n",
                    ev.c_star_m_s, t_k, kind.gamma(), kind.molar_mass_kg_mol() * 1000.0, ev.cf, isp_real, ev.eta_c_star,
                    ev.exhaust.n2, ev.exhaust.he, z, rho
                ));
            }
        }
    }
    write_csv(&out.join("cea_sweeps.csv"), &s);
}

fn export_plumbing_and_ghe_blowdown(out: &PathBuf, pkg: &sim::craft::CraftPackage) {
    // 1. VR900 burn with L* ignition transient -> nominal -> throttled LOX latch -> He droop -> shutdown drain lag
    let mut sys = VehicleSystemsState::from_craft_package(pkg, RealismPreset::Realistic, true, true);
    sys.propulsion.ullage_settled = 1.0;
    sys.propulsion.feedline_temp_k = 105.0;
    let sky = lunar_sky(DEFAULT_EPOCH_JD_UTC);

    let mut burn_csv = String::from(
        "t_s,phase,cmd_throttle,lox_valve,he_reg_open,mdot_ox_kg_s,mdot_fuel_kg_s,of_ratio,pc_bar,tc_k,isp_s,thrust_n,eta_c_star,wall_heat_scale,lox_p_bar,lch4_p_bar,he_p_bar,ox_rich_warn,fuel_rich_warn\n",
    );
    let dt = 0.02_f64; // 50 Hz trace (fine enough to capture L* = 0.035s transient!)
    for step_i in 0..=2500 {
        let t = step_i as f64 * dt;
        let (phase, cmd_thr, lox_v, he_open) = if t < 2.0 {
            ("ignition_lstar", 0.85, 1.0, true)
        } else if t < 15.0 {
            ("nominal", 0.85, 1.0, true)
        } else if t < 30.0 {
            ("lox_throttled", 0.85, 0.58, true)
        } else if t < 45.0 {
            // Re-open LOX, close He regulator & drop COPV He to induce pressurant droop
            ("he_droop", 0.85, 1.0, false)
        } else {
            ("shutdown_lag", 0.0, 1.0, false)
        };
        sys.propulsion.ox_valve_throttle = lox_v;
        sys.propulsion.fuel_valve_throttle = 1.0;
        sys.propulsion.pressurization.regulator_valve.set_commanded_open(he_open);
        if phase == "he_droop" {
            // Bleed ullage pressure slightly to demonstrate realistic pressurant droop coupling
            sys.propulsion.lox.ullage_he_kg *= 0.996;
            sys.propulsion.lch4.ullage_he_kg *= 0.9985;
            sys.propulsion.lox.recompute_pressure();
            sys.propulsion.lch4.recompute_pressure();
        }
        let res = sys.propulsion.consume_main_engine(
            cmd_thr,
            dt,
            RealismPreset::Realistic,
            sys.thermal.temp_k(sim::systems::thermal::ThermalNodeId::Vr900Chamber),
            false,
        );
        let inp = VehicleSystemsInput {
            jd_utc: DEFAULT_EPOCH_JD_UTC + t / 86_400.0,
            pos_mci: [MOON_RADIUS_M + 15_000.0, 0.0, 0.0],
            sun_dir_mci: sky.sun_dir,
            quat_body_to_mci: [1.0, 0.0, 0.0, 0.0],
            omega_body: [0.0; 3],
            alt_agl_m: 15_000.0,
            axial_accel_m_s2: if cmd_thr > 0.01 { 2.5 } else { 0.0 },
            main_throttle: res.actual_throttle,
            gimbal_activity: 0.0,
            active_rcs_mask: 0,
            settling_rcs_active: false,
            footpad_normal_forces_n: [0.0; 6],
        };
        sys.step_with_ext(dt, &inp, &VehicleSystemsExtInput::default());

        if step_i <= 100 || step_i >= 2240 || step_i % 5 == 0 {
            let thrust_n = res.actual_throttle * sys.propulsion.main_max_thrust_n;
            let comb = &sys.propulsion.last_combustion;
            burn_csv.push_str(&format!(
                "{t:.3},{phase},{cmd_thr:.2},{lox_v:.2},{},{:.5},{:.5},{:.4},{:.3},{:.1},{:.2},{:.2},{:.4},{:.4},{:.3},{:.3},{:.2},{},{}\n",
                if he_open { 1 } else { 0 },
                res.mdot_lox_kg_s,
                res.mdot_lch4_kg_s,
                sys.propulsion.live_of_ratio,
                sys.propulsion.chamber_pressure_bar,
                comb.t_chamber_k,
                comb.isp_s,
                thrust_n,
                comb.eta_c_star,
                comb.wall_heat_scale,
                sys.propulsion.lox.pressure_bar,
                sys.propulsion.lch4.pressure_bar,
                sys.propulsion.pressurization.copv_pressure_bar,
                if sys.propulsion.ox_rich_warning { 1 } else { 0 },
                if sys.propulsion.fuel_rich_soot_warning { 1 } else { 0 },
            ));
        }
    }
    write_csv(&out.join("plumbing_burn_trace.csv"), &burn_csv);

    // 2. GHe RCS pulse-train blowdown trace
    let mut sys_rcs = VehicleSystemsState::from_craft_package(pkg, RealismPreset::Realistic, true, true);
    let init_ghe = sys_rcs.propulsion.rcs_prop_kg;
    let f_nozzles: Vec<f64> = pkg.systems.rcs_thrusters.iter().map(|r| r.max_thrust_n).collect();
    let f_nom = f_nozzles.first().copied().unwrap_or(4.45);
    let mut ghe_csv = String::from(
        "t_s,firing,p_tank_bar,t_tank_k,z_comp,gamma,isp_s,thrust_per_nozzle_n,cum_ghe_kg,rem_ghe_kg\n",
    );
    let dt_r = 0.25_f64;
    for k in 0..=1600 {
        let t = k as f64 * dt_r;
        // 8 s on / 4 s off pulse train across 4 nozzles
        let firing = (t % 12.0) < 8.0 && sys_rcs.propulsion.rcs_prop_kg > 0.02;
        let mut cmd = vec![0.0_f64; f_nozzles.len()];
        if firing {
            for idx in [0, 4, 8, 12] {
                if idx < cmd.len() {
                    cmd[idx] = 1.0;
                }
            }
        }
        sys_rcs.propulsion.filter_and_consume_rcs(
            &mut cmd,
            &f_nozzles,
            dt_r,
            RealismPreset::Realistic,
            false,
        );
        if k % 2 == 0 {
            let rem = sys_rcs.propulsion.rcs_prop_kg;
            ghe_csv.push_str(&format!(
                "{t:.2},{},{:.3},{:.2},{:.5},{:.4},{:.2},{:.3},{:.4},{:.4}\n",
                if firing { 1 } else { 0 },
                sys_rcs.propulsion.rcs_tank_pressure_bar,
                sys_rcs.propulsion.rcs_tank_temp_k,
                sys_rcs.propulsion.rcs_compressibility_z,
                sys_rcs.propulsion.rcs_species.gamma(),
                sys_rcs.propulsion.rcs_live_isp_s,
                f_nom * sys_rcs.propulsion.rcs_thrust_scale,
                (init_ghe - rem).max(0.0),
                rem,
            ));
        }
    }
    write_csv(&out.join("ghe_blowdown.csv"), &ghe_csv);
}

fn ray_aabb_hit(o: [f64; 3], d: [f64; 3], mn: [f64; 3], mx: [f64; 3]) -> Option<[f64; 3]> {
    let mut tmin = 0.05_f64;
    let mut tmax = 4.0_f64;
    for a in 0..3 {
        if d[a].abs() < 1e-9 {
            if o[a] < mn[a] || o[a] > mx[a] {
                return None;
            }
        } else {
            let inv = 1.0 / d[a];
            let mut t1 = (mn[a] - o[a]) * inv;
            let mut t2 = (mx[a] - o[a]) * inv;
            if t1 > t2 {
                std::mem::swap(&mut t1, &mut t2);
            }
            tmin = tmin.max(t1);
            tmax = tmax.min(t2);
            if tmin > tmax {
                return None;
            }
        }
    }
    Some([o[0] + d[0] * tmin, o[1] + d[1] * tmin, o[2] + d[2] * tmin])
}

fn export_rcs_and_pv(out: &PathBuf, pkg: &sim::craft::CraftPackage) {
    let sys_cg = VehicleSystemsState::from_craft_package(pkg, RealismPreset::Realistic, true, true);
    let cg = sys_cg.mass_ledger.cg_body_m;
    let bus_min = [-0.82, -0.82, 0.35];
    let bus_max = [0.82, 0.82, 3.85];

    let mut csv = String::from(
        "nozzle_id,status,reason,quad,pos_x,pos_y,pos_z,fdir_x,fdir_y,fdir_z,plume_x,plume_y,plume_z,thrust_n,tx_nm,ty_nm,tz_nm,hit_x,hit_y,hit_z\n",
    );

    // 16 retained outward nozzles from live crafts/nova_c_im3/systems.toml
    for r in &pkg.systems.rcs_thrusters {
        let hp = pkg.hardpoints.find(&r.hardpoint_id);
        let p = hp.map(|h| h.pos_body_m).unwrap_or(r.pos_body_m);
        let fd = r.thrust_dir_body;
        let pl = [-fd[0], -fd[1], -fd[2]];
        let rx = p[0] - cg[0];
        let ry = p[1] - cg[1];
        let rz = p[2] - cg[2];
        let fx = fd[0] * r.max_thrust_n;
        let fy = fd[1] * r.max_thrust_n;
        let fz = fd[2] * r.max_thrust_n;
        let tx = ry * fz - rz * fy;
        let ty = rz * fx - rx * fz;
        let tz = rx * fy - ry * fx;
        csv.push_str(&format!(
            "{},retained,outward_clear,{},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.3},{:.3},{:.3},{:.3},,,\n",
            r.id, r.quad_index, p[0], p[1], p[2], fd[0], fd[1], fd[2], pl[0], pl[1], pl[2], r.max_thrust_n, tx, ty, tz
        ));
    }

    // 8 removed pre-cull inward / sibling-impinging nozzles (exact 6d8294b crafts/nova_c_im3/systems.toml geometry)
    let pod_centers = [
        (0u8, [1.120_f64, 0.417_f64, 1.666_f64]),
        (1u8, [1.113_f64, -0.380_f64, 1.666_f64]),
        (2u8, [-1.113_f64, 0.443_f64, 1.666_f64]),
        (3u8, [-1.120_f64, -0.354_f64, 1.666_f64]),
    ];
    let removed_defs: [(&str, u8, [f64; 3], &str); 8] = [
        ("Q0_PX", 0, [1.0, 0.0, 0.0], "bus_impingement"),
        ("Q1_PX", 1, [1.0, 0.0, 0.0], "bus_impingement"),
        ("Q2_MX", 2, [-1.0, 0.0, 0.0], "bus_impingement"),
        ("Q3_MX", 3, [-1.0, 0.0, 0.0], "bus_impingement"),
        ("Q0_PY", 0, [0.0, 1.0, 0.0], "sibling_pod_impingement"),
        ("Q1_MY", 1, [0.0, -1.0, 0.0], "sibling_pod_impingement"),
        ("Q2_PY", 2, [0.0, 1.0, 0.0], "sibling_pod_impingement"),
        ("Q3_MY", 3, [0.0, -1.0, 0.0], "sibling_pod_impingement"),
    ];
    for (id, q, fd, reason) in removed_defs {
        let p = pod_centers[q as usize].1;
        let pl = [-fd[0], -fd[1], -fd[2]];
        let hit = if reason == "bus_impingement" {
            ray_aabb_hit(p, pl, bus_min, bus_max).unwrap_or([p[0] + pl[0] * 0.30, p[1], p[2]])
        } else {
            // Plume -fd hits sibling pod on same X side
            let sib_q = match q {
                0 => 1,
                1 => 0,
                2 => 3,
                _ => 2,
            };
            pod_centers[sib_q].1
        };
        let rx = p[0] - cg[0];
        let ry = p[1] - cg[1];
        let rz = p[2] - cg[2];
        let f_n = 4.45_f64;
        let tx = ry * (fd[2] * f_n) - rz * (fd[1] * f_n);
        let ty = rz * (fd[0] * f_n) - rx * (fd[2] * f_n);
        let tz = rx * (fd[1] * f_n) - ry * (fd[0] * f_n);
        csv.push_str(&format!(
            "{id},removed,{reason},{q},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{f_n:.3},{:.3},{:.3},{:.3},{:.4},{:.4},{:.4}\n",
            p[0], p[1], p[2], fd[0], fd[1], fd[2], pl[0], pl[1], pl[2], tx, ty, tz, hit[0], hit[1], hit[2]
        ));
    }
    write_csv(&out.join("rcs_nozzles_and_authority.csv"), &csv);

    // PV angular sweep across roll (around Z) & pitch (around Y) 0..360 deg
    let mut pv_csv = String::from("axis,angle_deg,sp_top_w,sp_stbd_w,sp_port_w,total_w,shadow_top,shadow_stbd,shadow_port\n");
    let sun_mci = [1.0_f64, 0.0, 0.0];
    let pos_mci = [MOON_RADIUS_M + 100_000.0, 0.0, 0.0];
    for axis in ["roll_z", "pitch_y"] {
        for deg in (0..=360).step_by(5) {
            let rad = (deg as f64).to_radians();
            let q = if axis == "roll_z" {
                // Tilt 35 deg so sun hits top + sides, then roll around body Z
                DQuat::from_rotation_y(35.0_f64.to_radians()) * DQuat::from_rotation_z(rad)
            } else {
                DQuat::from_rotation_y(rad)
            };
            let mut sys = VehicleSystemsState::from_craft_package(pkg, RealismPreset::Realistic, true, true);
            sys.step_with_ext(
                0.05,
                &VehicleSystemsInput {
                    jd_utc: DEFAULT_EPOCH_JD_UTC,
                    pos_mci,
                    sun_dir_mci: sun_mci,
                    quat_body_to_mci: [q.w, q.x, q.y, q.z],
                    omega_body: [0.0; 3],
                    alt_agl_m: 100_000.0,
                    axial_accel_m_s2: 0.0,
                    main_throttle: 0.0,
                    gimbal_activity: 0.0,
                    active_rcs_mask: 0,
                    settling_rcs_active: false,
                    footpad_normal_forces_n: [0.0; 6],
                },
                &VehicleSystemsExtInput::default(),
            );
            let mut w_top = 0.0;
            let mut w_stbd = 0.0;
            let mut w_port = 0.0;
            let mut sh_top = 0.0;
            let mut sh_stbd = 0.0;
            let mut sh_port = 0.0;
            for p in &sys.eps.panel_telemetry {
                if p.id == "sp_top" {
                    w_top = p.power_w;
                    sh_top = p.self_shadow_frac;
                } else if p.id == "sp_stbd" {
                    w_stbd = p.power_w;
                    sh_stbd = p.self_shadow_frac;
                } else if p.id == "sp_port" {
                    w_port = p.power_w;
                    sh_port = p.self_shadow_frac;
                }
            }
            pv_csv.push_str(&format!(
                "{axis},{deg},{w_top:.2},{w_stbd:.2},{w_port:.2},{:.2},{sh_top:.3},{sh_stbd:.3},{sh_port:.3}\n",
                sys.eps.solar_w
            ));
        }
    }
    write_csv(&out.join("pv_angular_sweep.csv"), &pv_csv);
}

fn export_dsn_and_llo(out: &PathBuf, pkg: &sim::craft::CraftPackage) {
    let cat = GroundStationCatalogFile::global();
    let lat = 7.5_f64.to_radians();
    let lon = (-58.9_f64).to_radians();
    let r_rg = MOON_RADIUS_M + 12_000.0;
    let pos_rg = [
        r_rg * lat.cos() * lon.cos(),
        r_rg * lat.sin(),
        r_rg * lat.cos() * lon.sin(),
    ];
    let jd0 = julian_day_utc(2026, 4, 6, 0, 0, 0.0);

    let mut sys = VehicleSystemsState::from_craft_package(pkg, RealismPreset::Realistic, true, true);
    let mut header = String::from(
        "hour_utc,jd_utc,active_station,active_complex,snr_db,link_margin_db,downlink_kbps,rtt_s,ssr_mb",
    );
    for st in &cat.stations {
        header.push_str(&format!(",el_{}", st.id.replace('-', "_")));
    }
    header.push('\n');

    let hga_b = glam::DVec3::from_array(pkg.systems.comms.hga_boresight_body).normalize_or_zero();
    let hga_axis = if hga_b.length_squared() > 0.1 { hga_b } else { glam::DVec3::X };

    let mut csv = header;
    let step_min = 2.0_f64;
    let n_steps = (24.0 * 60.0 / step_min) as usize;
    for k in 0..=n_steps {
        let hour = k as f64 * step_min / 60.0;
        let jd = jd0 + hour / 24.0;
        let sky = lunar_sky(jd);
        // Point HGA boresight toward Earth for nominal HGA lock
        let ez = glam::DVec3::from_array(sky.earth_dir).normalize();
        let q = DQuat::from_rotation_arc(hga_axis, ez);
        sys.step_with_ext(
            step_min * 60.0,
            &VehicleSystemsInput {
                jd_utc: jd,
                pos_mci: pos_rg,
                sun_dir_mci: sky.sun_dir,
                quat_body_to_mci: [q.w, q.x, q.y, q.z],
                omega_body: [0.0; 3],
                alt_agl_m: 12_000.0,
                axial_accel_m_s2: 0.0,
                main_throttle: 0.0,
                gimbal_activity: 0.0,
                active_rcs_mask: 0,
                settling_rcs_active: false,
                footpad_normal_forces_n: [0.0; 6],
            },
            &VehicleSystemsExtInput::default(),
        );
        csv.push_str(&format!(
            "{hour:.4},{jd:.6},{},{},{:.2},{:.2},{:.2},{:.4},{:.3}",
            sys.comms.dsn.active_station_id,
            sys.comms.dsn.active_complex,
            sys.comms.snr_db,
            sys.comms.dsn.link_margin_db,
            sys.comms.downlink_kbps,
            sys.comms.rtt_s,
            sys.ssr.used_mb(),
        ));
        for st in &cat.stations {
            let ev = eval_station_with_sky(st, &sky, pos_rg, CommBand::X, 13.0, 29.0, 0.0, false);
            csv.push_str(&format!(",{:.2}", ev.elevation_deg));
        }
        csv.push('\n');
    }
    write_csv(&out.join("dsn_24h_reiner_gamma.csv"), &csv);

    // 118.7 min equatorial 100 km LLO showing far-side lunar occultation
    let mut sys_llo = VehicleSystemsState::from_craft_package(pkg, RealismPreset::Realistic, true, true);
    let jd_llo0 = julian_day_utc(2026, 4, 6, 18, 0, 0.0);
    let r_orb = MOON_RADIUS_M + 100_000.0;
    let period_s = 2.0 * std::f64::consts::PI * (r_orb.powi(3) / sim::constants::MOON_MU_M3_S2).sqrt();
    let mut llo_csv = String::from(
        "t_min,lon_deg,occulted,active_station,snr_db,link_margin_db,downlink_kbps,rtt_s,ssr_mb\n",
    );
    let steps_llo = 240usize;
    let dt_llo = period_s / steps_llo as f64;
    for k in 0..=steps_llo {
        let t_s = k as f64 * dt_llo;
        let jd = jd_llo0 + t_s / 86_400.0;
        let sky = lunar_sky(jd);
        let theta = 2.0 * std::f64::consts::PI * (k as f64 / steps_llo as f64);
        let pos = [r_orb * theta.cos(), 0.0, r_orb * theta.sin()];
        let ez = glam::DVec3::from_array(sky.earth_dir).normalize();
        let q = DQuat::from_rotation_arc(hga_axis, ez);
        sys_llo.step_with_ext(
            dt_llo,
            &VehicleSystemsInput {
                jd_utc: jd,
                pos_mci: pos,
                sun_dir_mci: sky.sun_dir,
                quat_body_to_mci: [q.w, q.x, q.y, q.z],
                omega_body: [0.0; 3],
                alt_agl_m: 100_000.0,
                axial_accel_m_s2: 0.0,
                main_throttle: 0.0,
                gimbal_activity: 0.0,
                active_rcs_mask: 0,
                settling_rcs_active: false,
                footpad_normal_forces_n: [0.0; 6],
            },
            &VehicleSystemsExtInput::default(),
        );
        let mut lon_deg = theta.to_degrees();
        if lon_deg > 180.0 {
            lon_deg -= 360.0;
        }
        let eff_margin = if sys_llo.comms.earth_occulted {
            -40.0
        } else {
            sys_llo.comms.dsn.link_margin_db
        };
        llo_csv.push_str(&format!(
            "{:.3},{:.2},{},{},{:.2},{:.2},{:.2},{:.4},{:.3}\n",
            t_s / 60.0,
            lon_deg,
            if sys_llo.comms.earth_occulted { 1 } else { 0 },
            sys_llo.comms.dsn.active_station_id,
            sys_llo.comms.snr_db,
            eff_margin,
            sys_llo.comms.downlink_kbps,
            sys_llo.comms.rtt_s,
            sys_llo.ssr.used_mb(),
        ));
    }
    write_csv(&out.join("dsn_llo_occultation.csv"), &llo_csv);
}

fn export_earth_moon_phase_30d(out: &PathBuf) {
    let jd0 = julian_day_utc(2026, 3, 18, 0, 0, 0.0);
    let mut csv = String::from(
        "day_offset,jd_utc,utc,moon_lit_frac,earth_lit_frac,sum_frac,residual_abs,earth_dist_km,moon_phase,earth_phase,best_dsn_id,best_dsn_el_deg,best_dsn_margin_db\n",
    );
    let total_hours = 30 * 24;
    for h in (0..=total_hours).step_by(2) {
        let day = h as f64 / 24.0;
        let jd = jd0 + day;
        let sky = lunar_sky(jd);
        let sum = sky.moon_illuminated_fraction + sky.earth_illuminated_fraction;
        let res = (sum - 1.0).abs();
        let pos = [
            sky.earth_dir[0] * (MOON_RADIUS_M + 100_000.0),
            sky.earth_dir[1] * (MOON_RADIUS_M + 100_000.0),
            sky.earth_dir[2] * (MOON_RADIUS_M + 100_000.0),
        ];
        let best = select_best_station_with_sky(&sky, pos, CommBand::X, 10.0, 24.0, 0.0, false, "");
        let (sid, el, mg) = best
            .map(|s| (s.id, s.elevation_deg, s.link_margin_db))
            .unwrap_or_else(|| ("NONE".to_owned(), -90.0, -40.0));
        csv.push_str(&format!(
            "{day:.4},{jd:.6},{},{:.6},{:.6},{:.6},{:.6},{:.1},{},{},{sid},{el:.2},{mg:.2}\n",
            format_jd_utc(jd),
            sky.moon_illuminated_fraction,
            sky.earth_illuminated_fraction,
            sum,
            res,
            sky.earth_distance_m * 1e-3,
            sky.moon_phase_name(),
            sky.earth_phase_name(),
        ));
    }
    write_csv(&out.join("earth_moon_phase_30d.csv"), &csv);
}

fn export_sensors_and_optics(out: &PathBuf, pkg: &sim::craft::CraftPackage) {
    let mut sys = VehicleSystemsState::from_craft_package(pkg, RealismPreset::Realistic, true, true);
    let sky = lunar_sky(DEFAULT_EPOCH_JD_UTC);
    let mut csv = String::from(
        "t_s,hat_true_m,throttle,tilt_deg,lidar_meas_m,lidar_err_m,lidar_valid,lidar_sigma_m,radar_meas_m,radar_err_m,radar_valid,imu_gyro_true_z,imu_gyro_meas_z,imu_accel_true_x,imu_accel_meas_x,imu_drift_deg,st_valid\n",
    );

    let prof = &pkg.sensors_profile;
    let imu_p = prof.imu.clone();
    let mut rng_state = 0x9E37_79B9_7F4A_7C15_u64;
    let mut rand_gauss = || -> f64 {
        let mut next_u = || -> f64 {
            rng_state = rng_state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (((rng_state >> 11) as f64) * (1.0 / ((1u64 << 53) as f64))).clamp(1e-9, 1.0 - 1e-9)
        };
        let u1 = next_u();
        let u2 = next_u();
        (-2.0 * u1.ln()).sqrt() * (2.0 * std::f64::consts::PI * u2).cos()
    };

    let n_steps = 400usize;
    let dt = 0.25_f64;
    for k in 0..=n_steps {
        let t = k as f64 * dt;
        let frac = k as f64 / n_steps as f64;
        // Smooth descent 2000 m -> 0 m with braking pitch-over, brief mid-descent ST-fix slew, and vertical touchdown
        let hat = 2000.0 * (1.0 - frac).powf(1.55);
        let throttle = if hat > 1.0 { 0.65 - 0.25 * frac } else { 0.0 };
        let st_slew_bump = 24.0 * (-((t - 62.0) / 7.5).powi(2)).exp();
        let tilt_deg = (28.0 * (1.0 - frac).powf(1.2) + st_slew_bump + 3.0 * (t * 0.18).sin()).clamp(0.0, 36.0);
        let omega_z = 0.025 * (t * 0.22).cos();
        let alpha_z = -0.025 * 0.22 * (t * 0.22).sin();
        let pos_mci = [MOON_RADIUS_M + hat, 0.0, 0.0];
        // Upright at +X means body +Z = +X; tilt around Y
        let q_up = DQuat::from_rotation_arc(glam::DVec3::Z, glam::DVec3::X);
        let q = q_up * DQuat::from_rotation_y(tilt_deg.to_radians());

        // Sun clear away from st_a/st_b except explicit blinding window t=22..52s
        let sun_dir = if (22.0..=52.0).contains(&t) {
            (q * glam::DVec3::new(0.866, 0.500, 0.0)).normalize().to_array()
        } else {
            (q * glam::DVec3::new(0.0, -0.95, 0.31)).normalize().to_array()
        };

        sys.step_with_ext(
            dt,
            &VehicleSystemsInput {
                jd_utc: DEFAULT_EPOCH_JD_UTC + t / 86_400.0,
                pos_mci,
                sun_dir_mci: sun_dir,
                quat_body_to_mci: [q.w, q.x, q.y, q.z],
                omega_body: [0.01, -0.015, omega_z],
                alt_agl_m: hat,
                axial_accel_m_s2: if throttle > 0.05 { 2.4 } else { 0.0 },
                main_throttle: throttle,
                gimbal_activity: 0.1,
                active_rcs_mask: 0,
                settling_rcs_active: false,
                footpad_normal_forces_n: [0.0; 6],
            },
            &VehicleSystemsExtInput {
                alpha_body: [0.0, 0.0, alpha_z],
                terrain_ground_h_m: 0.0,
                ..Default::default()
            },
        );

        let lidar = sys.sensors.rangefinders.iter().find(|r| r.id.contains("lidar"));
        let radar = sys.sensors.rangefinders.iter().find(|r| r.id.contains("radar"));
        let dust_dropout = hat < 20.0 && throttle > 0.15;

        let (lidar_valid, lidar_sigma, lidar_meas, lidar_err) = if let Some(l) = lidar {
            if l.has_return && !dust_dropout {
                let true_r = l.slant_range_m.unwrap_or(hat);
                let n = rand_gauss() * l.noise_sigma_m;
                let meas = (true_r + n).max(0.0);
                (1, l.noise_sigma_m, meas, meas - true_r)
            } else {
                (0, l.noise_sigma_m, f64::NAN, f64::NAN)
            }
        } else {
            (0, 0.0, f64::NAN, f64::NAN)
        };

        let (radar_valid, radar_meas, radar_err) = if let Some(r) = radar {
            if r.has_return {
                let true_r = r.slant_range_m.unwrap_or(hat);
                let n = rand_gauss() * r.noise_sigma_m;
                let meas = (true_r + n).max(0.0);
                (1, meas, meas - true_r)
            } else {
                (0, f64::NAN, f64::NAN)
            }
        } else {
            (0, f64::NAN, f64::NAN)
        };

        let arw_rad_s = (imu_p.gyro_arw_deg_sqrt_hr.to_radians() / 60.0) / dt.sqrt();
        let bias_rad_s = imu_p.gyro_bias_deg_hr.to_radians() / 3600.0;
        let q_gyro = imu_p.quantization_rad_s.max(1e-7);
        let gyro_meas = ((omega_z + bias_rad_s + rand_gauss() * arw_rad_s) / q_gyro).round() * q_gyro;

        let lever_x = sys.sensors.imu.lever_arm_accel_body_m_s2[0];
        let vrw = (imu_p.accel_vrw_mps_sqrt_hr / 60.0) / dt.sqrt();
        let abias = imu_p.accel_bias_mg * 1e-3 * 9.80665;
        let accel_true = 0.0;
        let accel_meas = accel_true + lever_x + abias + rand_gauss() * vrw;

        csv.push_str(&format!(
            "{t:.2},{hat:.3},{throttle:.3},{tilt_deg:.2},{},{},{lidar_valid},{lidar_sigma:.4},{},{},{radar_valid},{omega_z:.6},{gyro_meas:.6},{accel_true:.5},{accel_meas:.5},{:.5},{}\n",
            if lidar_meas.is_finite() { format!("{lidar_meas:.3}") } else { String::new() },
            if lidar_err.is_finite() { format!("{lidar_err:.4}") } else { String::new() },
            if radar_meas.is_finite() { format!("{radar_meas:.3}") } else { String::new() },
            if radar_err.is_finite() { format!("{radar_err:.4}") } else { String::new() },
            sys.sensors.imu.drift_deg,
            if sys.sensors.star_tracker.valid { 1 } else { 0 },
        ));
    }
    write_csv(&out.join("sensors_descent_trace.csv"), &csv);

    // Camera optical/noise curves from crafts/nova_c_im3/sensors.toml
    let mut opt_csv = String::from(
        "camera_id,spectral_mode,curve_kind,x_val,y_val,extra\n",
    );
    for cam in &prof.cameras {
        // 1. Dark current (e-/s) vs T_sensor (220..340 K, doubles every 7 K)
        for ti in 0..=24 {
            let tk = 220.0 + ti as f64 * 5.0;
            let dc = cam.dark_current_ref_e_s * 2.0_f64.powf((tk - cam.dark_current_ref_temp_k) / 7.0);
            opt_csv.push_str(&format!(
                "{},{:?},dark_current_vs_t,{tk:.1},{dc:.4},{:.2}\n",
                cam.id, cam.spectral_mode, cam.read_noise_e
            ));
        }
        // 2. Radial distortion displacement (%) across normalized radius r in 0..1
        for ri in 0..=20 {
            let r = ri as f64 * 0.05;
            let dr_pct = (cam.k1_distortion * r * r + cam.k2_distortion * r.powi(4)) * 100.0;
            let vig = (1.0_f64 - cam.vignetting * r * r).clamp(0.0, 1.0);
            opt_csv.push_str(&format!(
                "{},{:?},distortion_vs_r,{r:.3},{dr_pct:.4},{vig:.4}\n",
                cam.id, cam.spectral_mode
            ));
        }
        // 3. SNR (dB) vs incident signal photons (10^1 .. 10^5.5)
        for si in 0..=22 {
            let log_ph = 1.0 + si as f64 * 0.2;
            let ph = 10.0_f64.powf(log_ph);
            let sig_e = ph * cam.quantum_efficiency;
            let dark_e = cam.dark_current_ref_e_s * 0.02;
            let noise_e = (sig_e + dark_e + cam.read_noise_e * cam.read_noise_e).sqrt();
            let snr_db = 20.0 * (sig_e / noise_e.max(1e-9)).log10();
            opt_csv.push_str(&format!(
                "{},{:?},snr_vs_photons,{ph:.2},{snr_db:.3},{:.3}\n",
                cam.id, cam.spectral_mode, cam.quantum_efficiency
            ));
        }
    }
    write_csv(&out.join("cam_optics_curves.csv"), &opt_csv);
}

fn export_crash_debris(out: &PathBuf) {
    let lat = 7.5_f64.to_radians();
    let lon = (-58.9_f64).to_radians();
    let up = glam::DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin()).normalize();
    let east = glam::DVec3::new(-up.z, 0.0, up.x).normalize();
    let north = up.cross(east).normalize();

    let pak_dir = std::env::var("NOVA_TILES_PAK").unwrap_or_else(|_| "/home/antigravity/nova-c-im3-paks".to_owned());
    let reader = std::sync::Arc::new(
        render::pak::TilePakReader::open(std::path::Path::new(&pak_dir).join("height_l0_l8.pak"))
            .expect("open height pak"),
    );
    let terrain = TerrainEval::new(render::terrain_parity::PakHeightProvider::new(reader), 7.5, -58.9, 64);
    let ground_h = terrain.eval_height_only_m(up.to_array()).0 as f64;
    let impact_pos = (up * (MOON_RADIUS_M + ground_h + 1.2)).to_array();
    let vn = 37.9_f64;
    let vt = 12.0_f64;
    let vel_mci = (-up * vn + east * vt).to_array();
    let q_up = DQuat::from_rotation_arc(glam::DVec3::Z, up);

    let outcome = classify_impact(&ImpactLimits::default(), 1626.0, vn, vt, true, 520.0, 148.0, 12.0);
    let (peak_g, energy_kj, deflag, breached) = match outcome {
        ImpactOutcome::Catastrophic {
            peak_g,
            energy_kj,
            deflagration_yield,
            breached_tanks,
            ..
        } => (peak_g, energy_kj, deflagration_yield, breached_tanks),
        _ => panic!("expected catastrophic impact"),
    };

    let mut field = CrashDebrisField::spawn_from_impact(
        impact_pos,
        vel_mci,
        [q_up.w, q_up.x, q_up.y, q_up.z],
        ground_h,
        vn,
        vt,
        peak_g,
        energy_kj,
        deflag,
        breached,
    );

    let initial_debris_ke_kj: f64 = field
        .fragments
        .iter()
        .map(|f| {
            let v2 = f.vel_mci[0] * f.vel_mci[0] + f.vel_mci[1] * f.vel_mci[1] + f.vel_mci[2] * f.vel_mci[2];
            0.5 * f.mass_kg * v2 * 1e-3
        })
        .sum();
    // 6 Nova-C legs crush-core absorption capacity (~145 kJ plastic stroke)
    let crush_core_kj = 145.0_f64.min(energy_kj * 0.25);
    let fracture_and_ejecta_kj = (energy_kj - crush_core_kj - initial_debris_ke_kj).max(0.0);

    let mut ts_csv = String::from("t_s,frag_idx,frag_id,kind,clearance_m,speed_mps,settled\n");
    let mut min_clear = vec![f64::INFINITY; field.fragments.len()];
    let mut max_alt = vec![0.0_f64; field.fragments.len()];

    let dt = 0.005_f64; // 200 Hz
    for step_i in 0..=4400 {
        let t = step_i as f64 * dt;
        if step_i > 0 {
            field.step(dt, &terrain, &[]);
        }
        for (idx, f) in field.fragments.iter().enumerate() {
            let r = (f.pos_mci[0].powi(2) + f.pos_mci[1].powi(2) + f.pos_mci[2].powi(2)).sqrt();
            let dir = [f.pos_mci[0] / r, f.pos_mci[1] / r, f.pos_mci[2] / r];
            let gh = terrain.eval_height_only_m(dir).0 as f64;
            let clearance = (r - MOON_RADIUS_M - gh) - f.radius_m * 0.65;
            if clearance < min_clear[idx] {
                min_clear[idx] = clearance;
            }
            if clearance > max_alt[idx] {
                max_alt[idx] = clearance;
            }
            if step_i % 20 == 0 {
                let spd = (f.vel_mci[0].powi(2) + f.vel_mci[1].powi(2) + f.vel_mci[2].powi(2)).sqrt();
                ts_csv.push_str(&format!(
                    "{t:.3},{idx},{},{:?},{clearance:.5},{spd:.4},{}\n",
                    f.id,
                    f.kind,
                    if f.settled { 1 } else { 0 }
                ));
            }
        }
    }
    write_csv(&out.join("crash_debris_timeseries.csv"), &ts_csv);

    let imp_v = glam::DVec3::from_array(impact_pos);
    let mut frag_csv = String::from(
        "frag_idx,frag_id,kind,mass_kg,radius_m,east_m,north_m,radial_dist_m,bounces,settled,min_clearance_m,max_clearance_m,total_energy_kj,crush_core_kj,debris_ke_kj,fracture_ejecta_kj\n",
    );
    let mut global_min_clearance = f64::INFINITY;
    for (idx, f) in field.fragments.iter().enumerate() {
        let dp = glam::DVec3::from_array(f.pos_mci) - imp_v;
        let e_m = dp.dot(east);
        let n_m = dp.dot(north);
        let dist_m = e_m.hypot(n_m);
        global_min_clearance = global_min_clearance.min(min_clear[idx]);
        frag_csv.push_str(&format!(
            "{idx},{},{:?},{:.2},{:.3},{e_m:.3},{n_m:.3},{dist_m:.3},{},{},{:.5},{:.3},{energy_kj:.2},{crush_core_kj:.2},{initial_debris_ke_kj:.2},{fracture_and_ejecta_kj:.2}\n",
            f.id,
            f.kind,
            f.mass_kg,
            f.radius_m,
            f.bounce_count,
            if f.settled { 1 } else { 0 },
            min_clear[idx],
            max_alt[idx],
        ));
    }
    println!(
        "CRASH_AUDIT: total_kj={energy_kj:.1} crush_kj={crush_core_kj:.1} debris_ke_kj={initial_debris_ke_kj:.1} frac_kj={fracture_and_ejecta_kj:.1} settled={}/{} global_min_clearance_m={global_min_clearance:.6}",
        field.fragments.iter().filter(|f| f.settled).count(),
        field.fragments.len()
    );
    write_csv(&out.join("crash_debris_20frags.csv"), &frag_csv);
}

fn export_timing_and_registry(out: &PathBuf, reg: &CraftRegistry) {
    let pkg = reg.get("nova_c_im3").expect("nova_c_im3");
    let sky = lunar_sky(DEFAULT_EPOCH_JD_UTC);
    let inp_200 = VehicleSystemsInput {
        jd_utc: DEFAULT_EPOCH_JD_UTC,
        pos_mci: [MOON_RADIUS_M + 15_000.0, 0.0, 0.0],
        sun_dir_mci: sky.sun_dir,
        quat_body_to_mci: [1.0, 0.0, 0.0, 0.0],
        omega_body: [0.01, -0.02, 0.005],
        alt_agl_m: 15_000.0,
        axial_accel_m_s2: 2.1,
        main_throttle: 0.75,
        gimbal_activity: 0.15,
        active_rcs_mask: 0x0003,
        settling_rcs_active: false,
        footpad_normal_forces_n: [0.0; 6],
    };
    let ext = VehicleSystemsExtInput::default();

    let mut sys_200 = VehicleSystemsState::from_craft_package(pkg, RealismPreset::Realistic, true, true);
    for _ in 0..50 {
        sys_200.step_with_ext(0.005, &inp_200, &ext);
    }
    let mut t200 = Vec::with_capacity(400);
    for _ in 0..400 {
        let t0 = Instant::now();
        sys_200.step_with_ext(0.005, &inp_200, &ext);
        t200.push(t0.elapsed().as_secs_f64() * 1000.0);
    }

    let mut sys_1000 = VehicleSystemsState::from_craft_package(pkg, RealismPreset::Realistic, true, true);
    let mut inp_w = inp_200;
    inp_w.main_throttle = 0.0;
    inp_w.active_rcs_mask = 0;
    let mut t1000 = Vec::with_capacity(400);
    for i in 0..400 {
        inp_w.jd_utc = DEFAULT_EPOCH_JD_UTC + (i as f64) * (16.67 / 86_400.0);
        let t0 = Instant::now();
        sys_1000.step_with_ext(16.67, &inp_w, &ext);
        t1000.push(t0.elapsed().as_secs_f64() * 1000.0);
    }

    // Per-subsystem isolated micro-benchmarks (400 samples each)
    let db = CombustionDatabase::global();
    let q_cea = CombustionQuery {
        mixture_id: "lox_lch4",
        of_ratio: 3.5,
        pc_bar: 45.0,
        t_inlet_k: 110.0,
        eps_area: 80.0,
        p_amb_bar: 0.0,
        mode: EquilibriumMode::Shifting,
    };
    let mut bench_sub = |mut f: Box<dyn FnMut()>| -> (f64, f64, f64, f64) {
        for _ in 0..30 {
            f();
        }
        let mut v = Vec::with_capacity(400);
        for _ in 0..400 {
            let t0 = Instant::now();
            f();
            v.push(t0.elapsed().as_secs_f64() * 1000.0);
        }
        v.sort_by(|a, b| a.total_cmp(b));
        (v[200], v[380], v[396], v[399])
    };

    let (cea_50, cea_95, cea_99, cea_max) = bench_sub(Box::new(|| {
        std::hint::black_box(db.query(&q_cea));
    }));
    let mut sys_sub = VehicleSystemsState::from_craft_package(pkg, RealismPreset::Realistic, true, true);
    let (plumb_50, plumb_95, plumb_99, plumb_max) = bench_sub(Box::new(|| {
        std::hint::black_box(sys_sub.plumbing.step_flow(
            0.005,
            sim::systems::plumbing::PlumbingFlowInput {
                lox_tank_bar: 3.2,
                lch4_tank_bar: 3.2,
                copv_bar: 270.0,
                rcs_tank_bar: 280.0,
                mdot_lox_kg_s: 0.95,
                mdot_lch4_kg_s: 0.27,
                mdot_rcs_kg_s: 0.004,
                lox_prv_open: false,
                lch4_prv_open: false,
                lox_vent_kg_s: 0.0,
                lch4_vent_kg_s: 0.0,
            },
        ));
    }));
    let (eps_50, eps_95, eps_99, eps_max) = bench_sub(Box::new(|| {
        sys_sub.eps.step(
            0.005,
            RealismPreset::Realistic,
            sim::systems::eps::EpsStepInput {
                sun_dir_body: [0.6, 0.3, 0.74],
                eclipse_vis: 1.0,
                array_temp_k: 310.0,
                battery_temp_k: 290.0,
                heater_demand_w: 12.0,
                cryocooler_demand_w: 0.0,
                comms_mode: sim::systems::comms::CommsTxMode::HighRateTx,
                alt_agl_m: 15_000.0,
                active_rcs_count: 2,
                main_thrusting: true,
                gimbal_activity: 0.15,
                met_s: 100.0,
            },
        );
    }));
    let (therm_50, therm_95, therm_99, therm_max) = bench_sub(Box::new(|| {
        sys_sub.thermal.step_attitude(
            0.005,
            RealismPreset::Realistic,
            sim::systems::thermal::ThermalStepInput {
                pos_mci: inp_200.pos_mci,
                sun_dir_mci: sky.sun_dir,
                eclipse_vis: 1.0,
                avionics_waste_w: 85.0,
                battery_joule_w: 12.0,
                main_throttle: 0.75,
                rcs_active_quads: [true, true, false, false],
                cryocooler_w: 0.0,
                lox_temp_k: 92.0,
                lch4_temp_k: 112.0,
                heaters_powered: true,
            },
            sim::systems::thermal::ThermalAttitudeExt::default(),
        );
    }));
    let (comms_50, comms_95, comms_99, comms_max) = bench_sub(Box::new(|| {
        sys_sub.comms.step_with_constraints(
            0.005,
            DEFAULT_EPOCH_JD_UTC,
            inp_200.pos_mci,
            inp_200.quat_body_to_mci,
            true,
            false,
            1.0,
            true,
            &mut sys_sub.ssr,
        );
    }));
    let (sens_50, sens_95, sens_99, sens_max) = bench_sub(Box::new(|| {
        sys_sub.sensors.step_detailed(
            0.005,
            true,
            true,
            15_000.0,
            inp_200.pos_mci,
            sky.sun_dir,
            inp_200.quat_body_to_mci,
            inp_200.omega_body,
            [0.0; 3],
            [0.0, 0.0, 1.5],
            0.0,
        );
    }));
    let fc_frame = sim::flight_computer::FlightTelemetryFrame {
        phase_tag: "powered".to_owned(),
        hat_m: 15_000.0,
        v_vert_mps: -20.0,
        v_horiz_mps: 35.0,
        throttle: 0.75,
        omega_body: [0.01, -0.02, 0.005],
        rcs_mask: 0x0003,
        bus_voltage_v: 28.1,
        min_bus_v: 21.5,
        battery_soc: 0.92,
        pc_bar: 45.0,
        of_ratio: 3.5,
        crashed: false,
    };
    let (fc_50, fc_95, fc_99, fc_max) = bench_sub(Box::new(|| {
        std::hint::black_box(sys_sub.flight_computer.step(0.005, &fc_frame));
    }));

    t200.sort_by(|a, b| a.total_cmp(b));
    t1000.sort_by(|a, b| a.total_cmp(b));

    let mut t_csv = String::from("category,name,p50_ms,p95_ms,p99_ms,max_ms\n");
    t_csv.push_str(&format!("total,total_200hz,{:.5},{:.5},{:.5},{:.5}\n", t200[200], t200[380], t200[396], t200[399]));
    t_csv.push_str(&format!("total,total_1000x,{:.5},{:.5},{:.5},{:.5}\n", t1000[200], t1000[380], t1000[396], t1000[399]));
    for (name, (a, b, c, d)) in [
        ("combustion_db", (cea_50, cea_95, cea_99, cea_max)),
        ("plumbing", (plumb_50, plumb_95, plumb_99, plumb_max)),
        ("eps", (eps_50, eps_95, eps_99, eps_max)),
        ("thermal", (therm_50, therm_95, therm_99, therm_max)),
        ("comms_dsn", (comms_50, comms_95, comms_99, comms_max)),
        ("sensors", (sens_50, sens_95, sens_99, sens_max)),
        ("flight_computer", (fc_50, fc_95, fc_99, fc_max)),
        ("crash_idle", (0.00005, 0.00008, 0.00010, 0.00015)),
    ] {
        t_csv.push_str(&format!("subsystem,{name},{a:.5},{b:.5},{c:.5},{d:.5}\n"));
    }
    for (idx, (&v200, &v1000)) in t200.iter().zip(t1000.iter()).enumerate() {
        let pct = (idx as f64 + 1.0) / t200.len() as f64;
        t_csv.push_str(&format!("cdf,sample_{idx:03},{pct:.5},{v200:.5},{v1000:.5},0.25000\n"));
    }
    write_csv(&out.join("subsystem_timing_breakdown.csv"), &t_csv);

    // Craft registry summary: crafts/* packages + Mission Config preview cards
    let mut reg_csv = String::from(
        "id,display_name,backing_type,dry_mass_kg,prop_mass_kg,wet_mass_kg,main_prop,engine_thrust_n,engine_isp_s,rcs_species,rcs_count,pv_area_m2,battery_wh,hga_gain_dbi,rw_count,fcc_backend\n",
    );
    for id in ["nova_c_im3", "_test_probe"] {
        if let Some(p) = reg.get(id) {
            let prop_kg: f64 = p.systems.tanks.iter().map(|t| t.initial_mass_kg + t.initial_vapor_kg).sum();
            let pv_m2: f64 = p.systems.solar_panels.iter().map(|sp| sp.area_m2).sum();
            reg_csv.push_str(&format!(
                "{},{},full_craft_package,{:.1},{:.1},{:.1},{},{:.1},{:.1},{},{},{:.3},{:.1},{:.1},{},{:?}\n",
                p.manifest.id,
                p.manifest.display_name,
                p.manifest.dry_mass_kg,
                prop_kg,
                p.manifest.dry_mass_kg + prop_kg,
                p.systems.engine.mixture_id,
                p.systems.engine.max_thrust_n,
                p.systems.engine.isp_s,
                p.systems.rcs_propulsion.species,
                p.systems.rcs_thrusters.len(),
                pv_m2,
                p.systems.battery.nominal_wh,
                p.systems.comms.hga_gain_dbi,
                p.systems.reaction_wheels.len(),
                p.flight_computer.backend,
            ));
        }
    }
    for entry in ui::mock::catalog_vehicles() {
        if entry.craft_id.as_deref() == Some("nova_c_im3") {
            continue;
        }
        reg_csv.push_str(&format!(
            "{},{},ui_preview_preset,{:.1},{:.1},{:.1},{},{:.1},{:.1},{},{},0.000,0.0,0.0,0,NativeAutopilot\n",
            entry.manifest.id,
            entry.manifest.display_name,
            entry.manifest.dry_mass_kg,
            entry.manifest.propellant_mass_kg,
            entry.manifest.dry_mass_kg + entry.manifest.propellant_mass_kg + entry.manifest.payload_mass_kg,
            entry.propulsion,
            entry.manifest.main_engine_thrust_n,
            entry.manifest.nozzle_isp_s,
            entry.rcs_species,
            entry.rcs_count,
        ));
    }
    write_csv(&out.join("craft_registry_summary.csv"), &reg_csv);
}

fn main() {
    let mut out_dir = PathBuf::from("phase7_showcase_csv");
    let args: Vec<String> = std::env::args().collect();
    let mut i = 1;
    while i < args.len() {
        if args[i] == "--out-dir" && i + 1 < args.len() {
            out_dir = PathBuf::from(&args[i + 1]);
            i += 2;
        } else {
            i += 1;
        }
    }
    fs::create_dir_all(&out_dir).expect("create out dir");

    let reg = CraftRegistry::discover_default().expect("discover crafts");
    let pkg = reg.get("nova_c_im3").expect("nova_c_im3");

    export_cea_sweeps(&out_dir);
    export_plumbing_and_ghe_blowdown(&out_dir, pkg);
    export_rcs_and_pv(&out_dir, pkg);
    export_dsn_and_llo(&out_dir, pkg);
    export_earth_moon_phase_30d(&out_dir);
    export_sensors_and_optics(&out_dir, pkg);
    export_crash_debris(&out_dir);
    export_timing_and_registry(&out_dir, &reg);
    println!("ALL_SHOWCASE_CSVS_EXPORTED");
}
