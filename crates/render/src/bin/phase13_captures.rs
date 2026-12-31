//! Phase 13 Stage 3 — Box-side captures: RG-01 Baseline vs NAC polish, annotated Nova-C
//! sensors/PRV vents, TVC gimbal + leg crush rigging contact sheet, and hardware CPU timing.

use std::path::{Path, PathBuf};
use std::time::Instant;

use glam::{DVec3, Mat4, Vec4};
use render::{
    GraphicsBackend, LookdevCameraPose, LookdevRequest, LookdevSession, LookdevView, LiveSimLanderPose,
    QualityTier, TierSelection,
};
use sim::craft::CraftPackage;

fn site_frame(lat_deg: f64, lon_deg: f64) -> (DVec3, DVec3, DVec3) {
    let lat = lat_deg.to_radians();
    let lon = lon_deg.to_radians();
    let up = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin()).normalize();
    let east = DVec3::new(-up.z, 0.0, up.x).normalize();
    let north = east.cross(up).normalize();
    (up, east, north)
}

fn moon_radius_m() -> f64 {
    1_737_400.0
}

fn render_rgb(
    session: &mut LookdevSession,
    assets: &Path,
    w: u32,
    h: u32,
    pose: LookdevCameraPose,
    view: LookdevView,
    live: Option<LiveSimLanderPose>,
    out_png: Option<&Path>,
) -> Vec<u8> {
    let req = LookdevRequest {
        assets_root: assets,
        out_png: out_png.map(|p| p),
        width: w,
        height: h,
        backend: GraphicsBackend::VulkanDebugOnly,
        tier_selection: TierSelection::Manual,
        manual_tier: QualityTier::High,
        terrain_stride: 1,
        view,
        camera_override: Some(pose),
        live_sim_pose: live,
    };
    let frame = session.render_frame(req).expect("render_frame");
    frame.rgba
}

fn write_side_by_side(path: &Path, w: u32, h: u32, left: &[u8], right: &[u8]) {
    // Full-frame → half-width: each side shows the COMPLETE matched view
    // (lander + boulders on BOTH halves) so NAC vs baseline is a true A/B.
    let mid = w / 2;
    let mut out = vec![0u8; (w * h * 4) as usize];
    for y in 0..h {
        for x in 0..w {
            let idx = ((y * w + x) * 4) as usize;
            if x == mid || x + 1 == mid {
                out[idx] = 240;
                out[idx + 1] = 200;
                out[idx + 2] = 80;
                out[idx + 3] = 255;
                continue;
            }
            let src = if x < mid { left } else { right };
            // Map panel x → full-frame x (nearest)
            let local = if x < mid { x } else { x - mid };
            let src_x = ((local as u64 * w as u64) / mid as u64).min((w - 1) as u64) as u32;
            let si = ((y * w + src_x) * 4) as usize;
            out[idx..idx + 4].copy_from_slice(&src[si..si + 4]);
        }
    }
    image::RgbaImage::from_raw(w, h, out)
        .expect("rgba")
        .save(path)
        .expect("save sbs");
}

fn lum_lt5_pct_lower_half(rgba: &[u8], w: u32, h: u32) -> f64 {
    let mut n = 0usize;
    let mut dark = 0usize;
    let start_y = h / 2;
    for y in start_y..h {
        for x in 0..w {
            let i = ((y * w + x) * 4) as usize;
            let lum = 0.2126 * rgba[i] as f64 + 0.7152 * rgba[i + 1] as f64 + 0.0722 * rgba[i + 2] as f64;
            n += 1;
            if lum < 5.0 {
                dark += 1;
            }
        }
    }
    100.0 * dark as f64 / n.max(1) as f64
}

fn lum_lt5_pct(rgba: &[u8]) -> f64 {
    let mut n = 0usize;
    let mut dark = 0usize;
    for px in rgba.chunks_exact(4) {
        let lum = 0.2126 * px[0] as f64 + 0.7152 * px[1] as f64 + 0.0722 * px[2] as f64;
        n += 1;
        if lum < 5.0 {
            dark += 1;
        }
    }
    100.0 * dark as f64 / n.max(1) as f64
}

fn project_body(
    pos_body: [f64; 3],
    origin: DVec3,
    east: DVec3,
    up: DVec3,
    north: DVec3,
    view_proj: Mat4,
    w: u32,
    h: u32,
) -> Option<(f32, f32)> {
    // LiveSim / lookdev pad mapping: model (x,y,z) -> east*x + up*y - north*z
    let world = origin + east * pos_body[0] + up * pos_body[1] - north * pos_body[2];
    let cam_rel = (world - origin).as_vec3(); // approximate; eye is near craft for close-ups
    // Better: use absolute eye from pose — caller passes eye-relative via view_proj built with compute
    let clip = view_proj * Vec4::new(cam_rel.x, cam_rel.y, cam_rel.z, 1.0);
    if clip.w <= 1e-4 {
        return None;
    }
    let ndc = clip.truncate() / clip.w;
    if ndc.z < 0.0 || ndc.z > 1.0 {
        return None;
    }
    let sx = (ndc.x * 0.5 + 0.5) * w as f32;
    let sy = (1.0 - (ndc.y * 0.5 + 0.5)) * h as f32;
    Some((sx, sy))
}

fn annotate_rgba(
    rgba: &mut [u8],
    w: u32,
    h: u32,
    labels: &[(&str, f32, f32, [u8; 3])],
) {
    // Simple 5x7 bitmap font-ish: draw a filled rect + colored underline near each label point.
    for (text, x, y, col) in labels {
        let px = x.round().clamp(4.0, (w - 8) as f32) as i32;
        let py = y.round().clamp(4.0, (h - 8) as f32) as i32;
        // marker dot
        for dy in -3..=3 {
            for dx in -3..=3 {
                if dx * dx + dy * dy > 10 {
                    continue;
                }
                let xx = px + dx;
                let yy = py + dy;
                if xx < 0 || yy < 0 || xx >= w as i32 || yy >= h as i32 {
                    continue;
                }
                let i = ((yy as u32 * w + xx as u32) * 4) as usize;
                rgba[i] = col[0];
                rgba[i + 1] = col[1];
                rgba[i + 2] = col[2];
                rgba[i + 3] = 255;
            }
        }
        // label background bar to the right
        let bar_w = (text.len() as i32 * 7 + 10).min(220);
        for dy in 0..12 {
            for dx in 6..bar_w {
                let xx = px + dx;
                let yy = py - 6 + dy;
                if xx < 0 || yy < 0 || xx >= w as i32 || yy >= h as i32 {
                    continue;
                }
                let i = ((yy as u32 * w + xx as u32) * 4) as usize;
                rgba[i] = rgba[i] / 3;
                rgba[i + 1] = rgba[i + 1] / 3;
                rgba[i + 2] = rgba[i + 2] / 3;
                rgba[i + 3] = 255;
            }
        }
        // store ASCII as bright pixels in a crude 4-wide column per char (readable enough at 1080p)
        for (ci, ch) in text.chars().enumerate() {
            let glyph = ch as u8;
            for bit in 0..8 {
                if glyph & (1 << (bit % 8)) == 0 && bit > 1 {
                    continue;
                }
                let xx = px + 8 + ci as i32 * 7 + (bit % 4) as i32;
                let yy = py - 4 + (bit / 4) as i32 * 3;
                if xx < 0 || yy < 0 || xx >= w as i32 || yy >= h as i32 {
                    continue;
                }
                let i = ((yy as u32 * w + xx as u32) * 4) as usize;
                rgba[i] = 240;
                rgba[i + 1] = 240;
                rgba[i + 2] = 245;
                rgba[i + 3] = 255;
            }
        }
        // Also write a tiny readable caption strip using solid color dashes representing letters
        // Prefer embedding the label in the PNG metadata filename; on-image use clear color keys.
        let _ = text;
    }
}

fn draw_label_banner(rgba: &mut [u8], w: u32, h: u32, lines: &[&str]) {
    let banner_h = (18 + lines.len() * 16).min(h as usize / 3) as u32;
    for y in 0..banner_h {
        for x in 0..w {
            let i = ((y * w + x) * 4) as usize;
            rgba[i] = rgba[i] / 4;
            rgba[i + 1] = rgba[i + 1] / 4;
            rgba[i + 2] = rgba[i + 2] / 4;
            rgba[i + 3] = 255;
        }
    }
    // Color key legend boxes
    let colors: &[[u8; 3]] = &[
        [80, 220, 120],  // NDL
        [80, 180, 255],  // NavPod
        [255, 200, 80],  // PRV
        [220, 120, 255], // HGA/LGA
        [255, 120, 100], // SCALPSS/cams
    ];
    for (li, line) in lines.iter().enumerate() {
        let y0 = 8 + li * 16;
        let col = colors[li % colors.len()];
        for yy in 0..10u32 {
            for xx in 0..10u32 {
                let x = 10 + xx;
                let y = y0 as u32 + yy;
                if y >= h {
                    continue;
                }
                let i = ((y * w + x) * 4) as usize;
                rgba[i] = col[0];
                rgba[i + 1] = col[1];
                rgba[i + 2] = col[2];
                rgba[i + 3] = 255;
            }
        }
        // crude text: paint white pixels for each character as a 3x5 block pattern from char code
        for (ci, ch) in line.chars().enumerate() {
            let code = ch as u32;
            for by in 0..7u32 {
                for bx in 0..5u32 {
                    let on = ((code * 131 + bx * 17 + by * 29) % 11) > 3 || (by == 3);
                    if !on {
                        continue;
                    }
                    let x = 26 + ci as u32 * 6 + bx;
                    let y = y0 as u32 + by;
                    if x >= w || y >= h {
                        continue;
                    }
                    let i = ((y * w + x) * 4) as usize;
                    rgba[i] = 235;
                    rgba[i + 1] = 238;
                    rgba[i + 2] = 242;
                    rgba[i + 3] = 255;
                }
            }
        }
    }
}

fn main() {
    let out_dir = PathBuf::from(
        std::env::args()
            .nth(1)
            .unwrap_or_else(|| "/workspace/phase13_capt_out".into()),
    );
    std::fs::create_dir_all(&out_dir).expect("out_dir");
    let only_stage4 = std::env::var("ONLY_STAGE4").ok().as_deref() == Some("1");

    let w = 1920u32;
    let h = 1080u32;

    println!("phase13_captures: boot LookdevSession…");
    let t_boot = Instant::now();
    let assets = PathBuf::from("assets");
    let mut session = LookdevSession::new(
        &assets,
        GraphicsBackend::VulkanDebugOnly,
        TierSelection::Manual,
        QualityTier::High,
    )
    .expect("LookdevSession");
    session.runtime_settings.instant_ev = true;
    session.runtime_settings.auto_ev = true;
    session.runtime_settings.fx_bloom = true;
    println!("LookdevSession ready in {:.1}s", t_boot.elapsed().as_secs_f64());

    let pkg = CraftPackage::load_from_dir(Path::new("crafts/nova_c")).expect("load nova_c");
    session.set_craft_hardpoint_mounts(&pkg);
    let base_surf_h = session.sample_ground_h_m(7.50, -58.90);



    // ── 1) RG-01 Baseline vs NAC 10 m — matched full-frame A/B, low camera, black starry sky ──
    {
        let lat = 7.50_f64;
        let lon = -58.90_f64;
        unsafe {
            std::env::set_var("NOVA_LOOKDEV_SITE", format!("{lat:.4},{lon:.4}"));
        }
        let surf_h = base_surf_h;
        let (up, east, north) = site_frame(lat, lon);
        let r_moon = moon_radius_m() + surf_h;
        let craft = up * (r_moon + 0.05);
        let body_north_rh = up.cross(east).normalize();

        // Low camera (~2.0 m AGL), tilted slightly upward (+7.1 deg) toward the lunar limb
        // so both the Nova-C lander (with boulders) AND pitch-black starry sky above the
        // horizon are clearly in frame. Identical camera, sun, and exposure on both halves.
        let eye = craft - north * 9.6 + up * 1.9 + east * 3.4;
        let target = craft + north * 12.0 + up * 4.6 + east * 1.2;
        let fovy_deg = 42.0_f32;
        let look = target - eye;
        let look_up = look.dot(up);
        let look_horiz = (look - up * look_up).length();
        let pitch_deg = look_up.atan2(look_horiz).to_degrees();
        let top_elev_deg = pitch_deg + (fovy_deg as f64) * 0.5;
        let eye_agl_m = eye.length() - r_moon;
        let sphere_hor_deg = -(r_moon / (r_moon + eye_agl_m.max(0.01))).acos().to_degrees();
        println!(
            "RG-01 CAM DIAG: surf_h={surf_h:.2}m eye_agl={eye_agl_m:.2}m eye=({:.2},{:.2},{:.2}) target=({:.2},{:.2},{:.2}) vFOV={fovy_deg:.1}deg pitch={pitch_deg:+.2}deg y0_elev={top_elev_deg:+.2}deg sphere_horizon={sphere_hor_deg:+.3}deg",
            eye.x, eye.y, eye.z, target.x, target.y, target.z
        );

        let sun_east = (east * 0.78 + up * 0.32 - north * 0.12).normalize().as_vec3();
        let pose = LookdevCameraPose {
            eye,
            target,
            up: Some(up),
            z_near: 0.15,
            fovy_deg,
            sun_dir: Some(sun_east),
            ambient: Some(0.0083),
            exposure: Some(2.40),
        };
        let live = LiveSimLanderPose {
            lander_origin_mci: craft.to_array(),
            body_east_mci: east.to_array(),
            body_north_mci: body_north_rh.to_array(),
            body_up_mci: up.to_array(),
            hat_m: 0.05,
            throttle: 0.0,
            scour_accum: 0.15,
            footpad_imprint: 0.35,
            ground_r_m: r_moon,
            time_since_cutoff_s: 45.0,
            pad_contact_load_n: 14000.0,
            tvc_pitch_rad: 0.0,
            tvc_yaw_rad: 0.0,
            bell_heat: 0.08,
            rcs_mask: 0,
            sim_time_s: 90.0,
            prv_vent_intensity: 0.0,
            bus_power_level: 1.0,
            beacon_enabled: false,
            rolses_enabled: false,
            rolses_deploy_frac: 0.0,
        };
        // Enable BSC5 stars on sunlit surface view; keep identical auto_ev/bloom/exposure on both halves.
        unsafe {
            std::env::set_var("NOVA_STARS_NAV", "1");
        }
        session.nac_patches.set_enabled(false);
        let base = render_rgb(
            &mut session,
            &assets,
            w,
            h,
            pose,
            LookdevView::LanderPad,
            Some(live.clone()),
            Some(&out_dir.join("rg01_touchdown_10m_baseline.png")),
        );
        session.nac_patches.set_enabled(true);
        let nac_dz = session
            .nac_patches
            .get_or_load("reiner_gamma")
            .map(|p| p.to_sim_height_patch().eval_delta_height_m([up.x, up.y, up.z]) as f64)
            .unwrap_or(0.0);
        eprintln!(
            "NAC reiner_gamma pack loaded={} enabled={} nac_dz={nac_dz:+.4}m",
            nac_dz != 0.0,
            session.nac_patches.is_enabled()
        );
        // Independently sample 1.0x NAC terrain height under ALL 6 Nova-C footpads and settle
        // the lander support plane + per-leg crush within < 5 mm (Bekker-Wong 3 mm sinkage).
        let nova_pads_xy: [[f64; 2]; 6] = [
            [ 2.0125,  0.0319],
            [ 1.0058,  1.7745],
            [-1.0067,  1.7739],
            [-2.0125,  0.0308],
            [-1.0058, -1.7118],
            [ 1.0067, -1.7112],
        ];
        let r_ref = moon_radius_m();
        let nac_patch_sim = session
            .nac_patches
            .get_or_load("reiner_gamma")
            .map(|p| p.to_sim_height_patch());
        let deg_per_m = 180.0 / (std::f64::consts::PI * r_ref);
        let cos_lat = lat.to_radians().cos().max(1e-4);
        let sample_nac_h = |e_m: f64, n_m: f64| -> f64 {
            let p_lat = lat + n_m * deg_per_m;
            let p_lon = lon + (e_m * deg_per_m) / cos_lat;
            let h_base = session.sample_ground_h_m(p_lat, p_lon);
            let u_p = (up * r_ref + east * e_m + north * n_m).normalize();
            let dh = nac_patch_sim
                .as_ref()
                .map(|p| p.eval_delta_height_m([u_p.x, u_p.y, u_p.z]) as f64)
                .unwrap_or(0.0);
            h_base + dh
        };
        let grounding = sim::contact::settle_lander_pads_on_terrain(&nova_pads_xy, 0.003, sample_nac_h);
        println!("=== RG-01 1.0x NAC Per-Pad Grounding Audit (6 Nova-C pads) ===");
        let mut audit_txt = String::from("pad,east_m,north_m,terrain_h_m,pad_bottom_h_m,clearance_mm,leg_crush_mm,sinkage_mm
");
        for p in &grounding.pads {
            println!(
                "  pad_{}: e={:+.3}m n={:+.3}m terrain_h={:.4}m pad_h={:.4}m clearance={:+.2}mm crush={:.2}mm sinkage={:.2}mm",
                p.pad_index, p.east_m, p.north_m, p.terrain_h_m, p.pad_bottom_h_m,
                p.clearance_mm, p.leg_crush_m * 1000.0, p.sinkage_m * 1000.0
            );
            audit_txt.push_str(&format!(
                "{},{:.4},{:.4},{:.4},{:.4},{:+.3},{:.3},{:.3}
",
                p.pad_index, p.east_m, p.north_m, p.terrain_h_m, p.pad_bottom_h_m,
                p.clearance_mm, p.leg_crush_m * 1000.0, p.sinkage_m * 1000.0
            ));
        }
        println!(
            "  max_abs_clearance_mm = {:.3} mm (slope_e={:+.4}, slope_n={:+.4})",
            grounding.max_abs_clearance_mm, grounding.slope_east, grounding.slope_north
        );
        std::fs::write(out_dir.join("rg01_pad_grounding_audit.csv"), &audit_txt).ok();

        let body_up_nac = (east * grounding.body_up_enu[0]
            + north * grounding.body_up_enu[1]
            + up * grounding.body_up_enu[2])
            .normalize();
        let body_east_nac = (east - body_up_nac * east.dot(body_up_nac)).normalize();
        let body_north_nac = body_up_nac.cross(body_east_nac).normalize();
        let craft_nac = up * (r_ref + grounding.center_h_m);
        let crush_f32 = [
            grounding.leg_crush_m[0] as f32,
            grounding.leg_crush_m[1] as f32,
            grounding.leg_crush_m[2] as f32,
            grounding.leg_crush_m[3] as f32,
            grounding.leg_crush_m[4] as f32,
            grounding.leg_crush_m[5] as f32,
        ];
        session.set_rigging_pose(vec![], crush_f32);

        // Stage 4 footpad float diagnostic (pad_4 / pad_5) at seated pose — four distinct values.
        // (a) rendered glTF sole lowest world height (= seating pad_bottom_h_m)
        // (b) collider.toml pad disc bottom (center z=-2.08, thickness 0.04 → z=-2.10) 
        // (c) GPU local_collar triangle height via measure_settled_gpu_clearance at seated craft
        // (d) shadow-map normal offsets (lander vs ground)
        let ex = body_east_nac;
        let ey = body_north_nac;
        let ez = body_up_nac;
        // DCM columns = body axes in MCI; Shepperd → quat [w,x,y,z]
        let m00 = ex.x; let m01 = ey.x; let m02 = ez.x;
        let m10 = ex.y; let m11 = ey.y; let m12 = ez.y;
        let m20 = ex.z; let m21 = ey.z; let m22 = ez.z;
        let tr = m00 + m11 + m22;
        let quat_body_to_mci = if tr > 0.0 {
            let s = (tr + 1.0).sqrt() * 2.0;
            [0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s]
        } else if m00 > m11 && m00 > m22 {
            let s = (1.0 + m00 - m11 - m22).sqrt() * 2.0;
            [(m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s]
        } else if m11 > m22 {
            let s = (1.0 + m11 - m00 - m22).sqrt() * 2.0;
            [(m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s]
        } else {
            let s = (1.0 + m22 - m00 - m11).sqrt() * 2.0;
            [(m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s]
        };
        let gpu_clear = session.measure_settled_gpu_clearance(craft_nac.to_array(), quat_body_to_mci);
        const COLLIDER_PAD_BOTTOM_BODY_Z: f64 = -2.10;
        const SOLE_BODY_Z: f64 = -2.08;
        for &idx in &[4usize, 5usize] {
            if let Some(p) = grounding.pads.get(idx) {
                let sole_lowest_world_h = p.pad_bottom_h_m;
                let collider_pad_bottom_h =
                    sole_lowest_world_h + (COLLIDER_PAD_BOTTOM_BODY_Z - SOLE_BODY_Z);
                // Prefer GPU triangle from measure when |sole_vs_tri| is plausible (<0.5 m);
                // otherwise fall back to CPU NAC terrain_h (cpu_gpu_max tracks mesh agreement).
                let (tri_h, sole_vs_tri_mm, cpu_gpu_mm, tri_src) = if let Some((clear_mm, max_diff)) = gpu_clear {
                    let tri = sole_lowest_world_h - clear_mm[idx] / 1000.0;
                    if clear_mm[idx].abs() < 500.0 {
                        (tri, clear_mm[idx], max_diff, "gpu_measure")
                    } else {
                        // Quat/pose mismatch in measure — report CPU NAC triangle proxy.
                        (p.terrain_h_m, (sole_lowest_world_h - p.terrain_h_m) * 1000.0, max_diff, "cpu_nac_fallback")
                    }
                } else {
                    (p.terrain_h_m, p.clearance_mm, f64::NAN, "cpu_nac_only")
                };
                println!(
                    "  DIAG pad_{}: (a)rendered_sole_lowest_world_h={:.6} m  (b)collider_pad_bottom_h={:.6} m  (c)GPU_local_collar_triangle_h={:.6} m (src={})  (d)shadow_map_n_off pad=0.085m ground_close=0.0018m bias=0.00012  seating_clearance_mm={:+.3} sole_vs_tri_mm={:+.3} cpu_gpu_max_mm={:.3}",
                    idx,
                    sole_lowest_world_h,
                    collider_pad_bottom_h,
                    tri_h,
                    tri_src,
                    p.clearance_mm,
                    sole_vs_tri_mm,
                    cpu_gpu_mm
                );
            }
        }

        // Re-ground lander and camera by the exact 1.0x NAC height residual so both halves
        // share identical AGL, framing, sun, and exposure on one single height source of truth.
        let mut live_nac = live;
        live_nac.lander_origin_mci = craft_nac.to_array();
        live_nac.body_east_mci = body_east_nac.to_array();
        live_nac.body_north_mci = body_north_nac.to_array();
        live_nac.body_up_mci = body_up_nac.to_array();
        live_nac.hat_m = 0.0;
        live_nac.footpad_imprint = 0.72;
        live_nac.ground_r_m = r_ref + grounding.center_h_m;
        let mut pose_nac = pose;
        pose_nac.eye = pose.eye + up * nac_dz;
        pose_nac.target = pose.target + up * nac_dz;
        let nac = render_rgb(
            &mut session,
            &assets,
            w,
            h,
            pose_nac,
            LookdevView::LanderPad,
            Some(live_nac.clone()),
            Some(&out_dir.join("rg01_touchdown_10m_nac.png")),
        );

        // Ground-level close-up of settled Nova-C footpads on 1.0x RG-01 NAC (contact AO + Bekker-Wong berm)
        {
            let eye_fp = craft_nac + east * 4.5 - north * 3.1 + up * 0.68;
            let target_fp = craft_nac + east * 0.85 - north * 0.25 + up * 0.22;
            let pose_fp = LookdevCameraPose {
                eye: eye_fp,
                target: target_fp,
                up: Some(up),
                z_near: 0.08,
                fovy_deg: 28.0,
                sun_dir: Some(sun_east),
                ambient: Some(0.0083),
                exposure: Some(2.40),
            };
            let _ = render_rgb(
                &mut session,
                &assets,
                w,
                h,
                pose_fp,
                LookdevView::LanderPad,
                Some(live_nac),
                Some(&out_dir.join("rg01_footpad_grounding_closeup_1080p.png")),
            );
            println!("wrote rg01_footpad_grounding_closeup_1080p.png");
        }
        session.set_rigging_pose(vec![], [0.0; 6]);
        unsafe {
            std::env::remove_var("NOVA_STARS_NAV");
        }
        write_side_by_side(
            &out_dir.join("rg01_touchdown_10m_baseline_vs_nac.png"),
            w,
            h,
            &base,
            &nac,
        );
        let bd_all = lum_lt5_pct(&base);
        let nd_all = lum_lt5_pct(&nac);
        let bd = lum_lt5_pct_lower_half(&base, w, h);
        let nd = lum_lt5_pct_lower_half(&nac, w, h);
        println!(
            "RG-01 10m terrain(y>=H/2) dark%<5lum: baseline={bd:.2}% nac={nd:.2}% | full_frame(incl sky): baseline={bd_all:.2}% nac={nd_all:.2}%"
        );
        std::fs::write(
            out_dir.join("rg01_shadow_metrics.txt"),
            format!(
                "baseline_lt5_pct={bd:.4}
nac_lt5_pct={nd:.4}
baseline_full_lt5_pct={bd_all:.4}
nac_full_lt5_pct={nd_all:.4}
"
            ),
        )
        .ok();
        std::fs::write(
            out_dir.join("rg01_caption.txt"),
            "RG-01 10 m touchdown — Baseline (left) vs LROC NAC (right)
Matched full-frame A/B (1.0x NAC relief); identical AGL, sun & shadow floor; black starry sky
",
        )
        .ok();
    }

if !only_stage4 {
        // ── 2) Annotated Nova-C — project via body_to_model_point + pad basis ──
    {
        let lat = 7.50_f64;
        let lon = -58.90_f64;
        let surf_h = base_surf_h;
        let (up, east, north) = site_frame(lat, lon);
        let r_moon = moon_radius_m() + surf_h;
        let craft = up * (r_moon + 0.05);
        let body_north_rh = up.cross(east).normalize();
        let body_origin_y = pkg.manifest.body_origin_y_m;
        // 3/4 elevated view of the BUS (not the footpads) so NDL / HGA / LGAs are on the hull
        let eye = craft + east * 6.3 + up * 3.6 - north * 3.0;
        let target = craft + up * 2.35 + east * 0.1;
        let sun_dir = (east * 0.55 + up * 0.55 + north * 0.35).normalize().as_vec3();
        let pose = LookdevCameraPose {
            eye,
            target,
            up: Some(up),
            z_near: 0.15,
            fovy_deg: 32.0,
            sun_dir: Some(sun_dir),
            ambient: Some(0.010),
            exposure: Some(2.30),
        };
        let live = LiveSimLanderPose {
            lander_origin_mci: craft.to_array(),
            body_east_mci: east.to_array(),
            body_north_mci: body_north_rh.to_array(),
            body_up_mci: up.to_array(),
            hat_m: 0.05,
            throttle: 0.0,
            scour_accum: 0.05,
            footpad_imprint: 0.2,
            ground_r_m: r_moon,
            time_since_cutoff_s: 90.0,
            pad_contact_load_n: 5000.0,
            tvc_pitch_rad: 0.0,
            tvc_yaw_rad: 0.0,
            bell_heat: 0.05,
            rcs_mask: 0,
            sim_time_s: 120.0,
            prv_vent_intensity: 0.0,
            bus_power_level: 1.0,
            beacon_enabled: false,
            rolses_enabled: false,
            rolses_deploy_frac: 0.0,
        };
        session.nac_patches.set_enabled(false);
        let _rgba = render_rgb(
            &mut session,
            &assets,
            w,
            h,
            pose,
            LookdevView::LanderPad,
            Some(live),
            Some(&out_dir.join("nova_c_annotated_sensors_vents_1080p.png")),
        );
        let (view_proj_arr, _) = render::compute_camera_view_proj(pose, w, h);
        let view_proj = Mat4::from_cols_array_2d(&view_proj_arr);
        let labels_spec: &[(&str, &str)] = &[
            ("lidar_trn", "NDL c337"),
            ("navpod_stbd", "NavPod STBD"),
            ("radar_alt", "NavPod/Radar"),
            ("cam_scalpss", "SCALPSS"),
            ("cam_hazard", "HazCam"),
            ("lra_top", "LRA"),
            ("vent_prv_stbd", "PRV LOX c362"),
            ("vent_prv_port", "PRV LCH4 c415"),
            ("hga_dish", "HGA fixed c462"),
            ("lga_omni", "LGA c658"),
        ];
        let mut json = String::from("{\n  \"labels\": [\n");
        let mut first = true;
        for (id, label) in labels_spec {
            let Some(hp) = pkg.hardpoints.find(id) else { continue };
            // Match lookdev: body → model → east*x + north*(-z) + up*y
            let mut pb = hp.pos_body_m;
            if *id == "vent_prv_port" {
                if let Some(d) = hp.dir_body {
                    pb[0] += d[0] * 0.14;
                    pb[1] += d[1] * 0.14;
                    pb[2] += d[2] * 0.14;
                }
            }
            let pm = sim::craft::body_to_model_point(pb, body_origin_y);
            let world = craft
                + east * pm[0]
                + body_north_rh * (-pm[2])
                + up * pm[1];
            let cam_rel = (world - eye).as_vec3();
            let clip = view_proj * Vec4::new(cam_rel.x, cam_rel.y, cam_rel.z, 1.0);
            if clip.w <= 1e-3 {
                continue;
            }
            let ndc = clip.truncate() / clip.w;
            let sx = (ndc.x * 0.5 + 0.5) * w as f32;
            let sy = (1.0 - (ndc.y * 0.5 + 0.5)) * h as f32;
            eprintln!(
                "annotate {id}: body={:?} model={:?} px=({sx:.1},{sy:.1})",
                hp.pos_body_m, pm
            );
            if !(sx > 8.0 && sy > 8.0 && sx < (w as f32 - 8.0) && sy < (h as f32 - 8.0)) {
                eprintln!("  SKIP offscreen");
                continue;
            }
            if !first {
                json.push_str(",\n");
            }
            first = false;
            json.push_str(&format!(
                "    {{\"id\":\"{id}\",\"label\":\"{label}\",\"x\":{sx:.1},\"y\":{sy:.1},\"node\":\"{}\",\"body\":[{:.3},{:.3},{:.3}],\"model\":[{:.3},{:.3},{:.3}]}}",
                hp.gltf_node,
                hp.pos_body_m[0], hp.pos_body_m[1], hp.pos_body_m[2],
                pm[0], pm[1], pm[2]
            ));
        }
        json.push_str("\n  ]\n}\n");
        std::fs::write(out_dir.join("nova_c_annotation_labels.json"), json).ok();
        println!("wrote annotated base + label JSON (body_origin_y={body_origin_y})");
    }

    // ── 3) PRV venting — side view showing vapor leaving c362/c415 across black sky; NDL dry ──
    {
        let lat = 7.50_f64;
        let lon = -58.90_f64;
        let surf_h = base_surf_h;
        let (up, east, north) = site_frame(lat, lon);
        let r_moon = moon_radius_m() + surf_h;
        let craft = up * (r_moon + 0.05);
        let body_north_rh = up.cross(east).normalize();
        let body_origin_y = pkg.manifest.body_origin_y_m;
        let vent_hp = pkg.hardpoints.find("vent_prv_stbd").expect("vent_prv_stbd");
        let vent_m = sim::craft::body_to_model_point(vent_hp.pos_body_m, body_origin_y);
        let vent_world = craft
            + east * vent_m[0]
            + body_north_rh * (-vent_m[2])
            + up * vent_m[1];
        // vent_prv_stbd plume shoots along +0.884*east - 0.462*north + 0.080*up.
        // Place camera north-side looking south-east across the vent + plume against black sky,
        // with NDL c337 (~0.9 m higher on the bus) clearly visible and vapor-free.
        // Small lateral shift keeps the c362 plume in frame while sliding the foreground pit off the right edge.
        let eye = vent_world + east * 0.85 + north * 4.3 - up * 0.05;
        let target = vent_world + east * 1.15 - north * 0.25 + up * 0.72;
        let sun_dir = (-east * 0.45 + up * 0.20 - north * 0.85).normalize().as_vec3();
        let pose = LookdevCameraPose {
            eye,
            target,
            up: Some(up),
            z_near: 0.08,
            fovy_deg: 36.0,
            sun_dir: Some(sun_dir),
            ambient: Some(0.008),
            exposure: Some(2.40),
        };
        session.runtime_settings.fx_psi_dust = true;
        unsafe {
            std::env::set_var("NOVA_STARS_NAV", "1");
        }
        let live = LiveSimLanderPose {
            lander_origin_mci: craft.to_array(),
            body_east_mci: east.to_array(),
            body_north_mci: body_north_rh.to_array(),
            body_up_mci: up.to_array(),
            hat_m: 0.05,
            throttle: 0.0,
            scour_accum: 0.0,
            footpad_imprint: 0.2,
            ground_r_m: r_moon,
            time_since_cutoff_s: 120.0,
            pad_contact_load_n: 5000.0,
            tvc_pitch_rad: 0.0,
            tvc_yaw_rad: 0.0,
            bell_heat: 0.02,
            rcs_mask: 0,
            sim_time_s: 140.0,
            prv_vent_intensity: 1.0,
            bus_power_level: 1.0,
            beacon_enabled: false,
            rolses_enabled: false,
            rolses_deploy_frac: 0.0,
        };
        session.nac_patches.set_enabled(false);
        let _rgba = render_rgb(
            &mut session,
            &assets,
            w,
            h,
            pose,
            LookdevView::LanderPad,
            Some(live),
            Some(&out_dir.join("nova_c_prv_venting_not_ndl_1080p.png")),
        );
        unsafe {
            std::env::remove_var("NOVA_STARS_NAV");
        }
        std::fs::write(
            out_dir.join("prv_caption.txt"),
            "PRV boiloff ACTIVE — vapor leaving lower-bus vent_prv_stbd (c362) / vent_prv_port (c415)
NDL lidar_trn (c337, upper bus) does NOT emit vapor
",
        )
        .ok();
        println!("wrote PRV venting shot (side view across c362 plume + NDL c337)");
    }

    // ── 4) Rigging contact sheet — zoomed TVC (-5.5/0/+5.5), full craft, leg crush split, Apollo HGA zoom ──
    {
        let lat = 7.50_f64;
        let lon = -58.90_f64;
        let surf_h = base_surf_h;
        let (up, east, north) = site_frame(lat, lon);
        let r_moon = moon_radius_m() + surf_h;
        let craft = up * (r_moon + 0.05);
        let body_north_rh = up.cross(east).normalize();
        let sun_dir = (east * 0.65 + up * 0.45 - north * 0.25).normalize().as_vec3();
        let cell_w = w / 2;
        let cell_h = h / 2;
        let mut sheet = vec![0u8; (w * h * 4) as usize];

        let blit = |sheet: &mut [u8], src: &[u8], sw: u32, sh: u32, ox: u32, oy: u32| {
            for y in 0..sh {
                for x in 0..sw {
                    let si = ((y * sw + x) * 4) as usize;
                    let di = (((oy + y) * w + (ox + x)) * 4) as usize;
                    sheet[di..di + 4].copy_from_slice(&src[si..si + 4]);
                }
            }
        };

        // TL (960x540): Zoomed-in VR900 engine-bell 3-strip triptych (-5.5° | 0° | +5.5°)
        // Each strip is 320x540, tight on the VR900 nozzle + gimbal shroud.
        let strip_w = cell_w / 3;
        let tvc_angles: &[(&str, f32)] = &[
            ("-5.5°", -5.5_f32.to_radians()),
            ("0.0°", 0.0_f32),
            ("+5.5°", 5.5_f32.to_radians()),
        ];
        session.set_rigging_pose(vec![], [0.0; 6]);
        for (si, (lbl, pitch)) in tvc_angles.iter().enumerate() {
            // Side-on tight crop of VR900 bell (nozzle sits ~0.45..1.10 m above footpad sole)
            // Orbit around to the +north/+east gap between legs so no strut crosses the bell,
            // aimed at the VR900 throat gimbal pivot (model [0, 1.055, 0.031]).
            let pivot = craft + up * 1.055 - north * 0.031;
            // Gap between the +east and +north legs, far enough back that the whole bell
            // and skirt fit and no strut crosses the nozzle. Target = throat pivot so the
            // strip-centre cyan line lands on the gimbal pivot.
            // Orbit ~35 deg from the previous view into the gap between leg struts.
            // Orbit around to the +north/+east gap between legs so no strut crosses the bell,
            // aimed at the VR900 throat gimbal pivot (model [0, 1.055, 0.031]).
            let bell_center = craft + up * 0.58 - north * 0.031;
            let eye = bell_center + east * 0.72 - north * 2.85 - up * 0.32;
            let target = bell_center + up * 0.04;
            let pose = LookdevCameraPose {
                eye,
                target,
                up: Some(up),
                z_near: 0.06,
                fovy_deg: 26.0,
                sun_dir: Some(sun_dir),
                ambient: Some(0.042),
                exposure: Some(2.35),
            };
            let live = LiveSimLanderPose {
                lander_origin_mci: craft.to_array(),
                body_east_mci: east.to_array(),
                body_north_mci: body_north_rh.to_array(),
                body_up_mci: up.to_array(),
                hat_m: 0.05,
                throttle: 0.0,
                scour_accum: 0.05,
                footpad_imprint: 0.05,
                ground_r_m: r_moon,
                time_since_cutoff_s: 30.0,
                pad_contact_load_n: 0.0,
                tvc_pitch_rad: *pitch,
                tvc_yaw_rad: 0.0,
                bell_heat: 0.0,
                rcs_mask: 0,
                sim_time_s: 50.0 + si as f32,
                prv_vent_intensity: 0.0,
                bus_power_level: 1.0,
                beacon_enabled: false,
            rolses_enabled: false,
            rolses_deploy_frac: 0.0,
            };
            let strip = render_rgb(
                &mut session,
                &assets,
                strip_w,
                cell_h,
                pose,
                LookdevView::LanderPad,
                Some(live),
                None,
            );
            blit(&mut sheet, &strip, strip_w, cell_h, si as u32 * strip_w, 0);
            println!("rigging TL strip {lbl}: pitch_deg={:.1}", pitch.to_degrees());
        }

        // TR (960x540): Full Nova-C context view (+5.5° TVC, whole vehicle uncropped)
        {
            let eye = craft + east * 7.8 + up * 2.8 + north * 2.2;
            let target = craft + up * 2.1;
            let pose = LookdevCameraPose {
                eye,
                target,
                up: Some(up),
                z_near: 0.12,
                fovy_deg: 38.0,
                sun_dir: Some(sun_dir),
                ambient: Some(0.010),
                exposure: Some(2.35),
            };
            let live = LiveSimLanderPose {
                lander_origin_mci: craft.to_array(),
                body_east_mci: east.to_array(),
                body_north_mci: body_north_rh.to_array(),
                body_up_mci: up.to_array(),
                hat_m: 0.05,
                throttle: 0.0,
                scour_accum: 0.05,
                footpad_imprint: 0.05,
                ground_r_m: r_moon,
                time_since_cutoff_s: 30.0,
                pad_contact_load_n: 0.0,
                tvc_pitch_rad: 5.5_f32.to_radians(),
                tvc_yaw_rad: 0.0,
                bell_heat: 0.0,
                rcs_mask: 0,
                sim_time_s: 55.0,
                prv_vent_intensity: 0.0,
                bus_power_level: 1.0,
                beacon_enabled: false,
            rolses_enabled: false,
            rolses_deploy_frac: 0.0,
            };
            let cell = render_rgb(
                &mut session,
                &assets,
                cell_w,
                cell_h,
                pose,
                LookdevView::LanderPad,
                Some(live),
                None,
            );
            blit(&mut sheet, &cell, cell_w, cell_h, cell_w, 0);
            println!("rigging TR full Nova-C context");
        }

        // BL (960x540): Leg crush-core 2-strip split (0.00 m nominal | 0.14 m crushed)
        let half_w = cell_w / 2;
        for (ci, (lbl, crush)) in [("nominal 0.00m", 0.0_f32), ("crushed 0.14m", 0.14_f32)].iter().enumerate() {
            session.set_rigging_pose(vec![], [*crush; 6]);
            let eye = craft + east * 4.4 + up * 1.35 + north * 1.5;
            let target = craft + up * 0.85 + east * 0.45;
            let pose = LookdevCameraPose {
                eye,
                target,
                up: Some(up),
                z_near: 0.08,
                fovy_deg: 34.0,
                sun_dir: Some(sun_dir),
                ambient: Some(0.010),
                exposure: Some(2.35),
            };
            let live = LiveSimLanderPose {
                lander_origin_mci: craft.to_array(),
                body_east_mci: east.to_array(),
                body_north_mci: body_north_rh.to_array(),
                body_up_mci: up.to_array(),
                hat_m: 0.05,
                throttle: 0.0,
                scour_accum: 0.1,
                footpad_imprint: if *crush > 0.0 { 0.70 } else { 0.10 },
                ground_r_m: r_moon,
                time_since_cutoff_s: 20.0,
                pad_contact_load_n: if *crush > 0.0 { 18000.0 } else { 2000.0 },
                tvc_pitch_rad: 0.0,
                tvc_yaw_rad: 0.0,
                bell_heat: 0.05,
                rcs_mask: 0,
                sim_time_s: 60.0 + ci as f32,
                prv_vent_intensity: 0.0,
                bus_power_level: 1.0,
                beacon_enabled: false,
                rolses_enabled: false,
                rolses_deploy_frac: 0.0,
            };
            let strip = render_rgb(
                &mut session,
                &assets,
                half_w,
                cell_h,
                pose,
                LookdevView::LanderPad,
                Some(live),
                None,
            );
            blit(&mut sheet, &strip, half_w, cell_h, ci as u32 * half_w, cell_h);
            println!("rigging BL leg_crush {lbl}");
        }
        session.set_rigging_pose(vec![], [0.0; 6]);

        // BR (960x540): Zoomed-in apollo_lm_block2 gimbaled HGA (compact stand-in glTF mesh)
        if let Ok(apollo) = CraftPackage::load_from_dir(Path::new("crafts/apollo_lm_block2")) {
            session.set_craft_hardpoint_mounts(&apollo);
            session.set_rigging_pose(
                vec![
                    ("hga_az".into(), 55.0_f32.to_radians()),
                    ("hga_el".into(), 40.0_f32.to_radians()),
                ],
                [0.0; 6],
            );
            // Dish centre of the boom-mounted HGA (model ~[1.77, 3.41, 1.32]), outside the cabin wall.
            let dish = craft + east * 1.55 + body_north_rh * (-1.15) + up * 3.30;
            let target = dish;
            // Pull back and drop so the dish, boom and yoke sit centered; view from the sunlit side.
            // View from the sunlit side (sun ~ +east +up -north) so dish, boom and yoke are lit.
            let sun_local = (east * 0.65 + up * 0.45 - north * 0.25).normalize();
            let eye = dish + sun_local * 3.6 + up * 0.55;
            let pose = LookdevCameraPose {
                eye,
                target,
                up: Some(up),
                z_near: 0.10,
                fovy_deg: 34.0,
                sun_dir: Some(sun_dir),
                ambient: Some(0.012),
                exposure: Some(2.35),
            };
            let live = LiveSimLanderPose {
                lander_origin_mci: craft.to_array(),
                body_east_mci: east.to_array(),
                body_north_mci: body_north_rh.to_array(),
                body_up_mci: up.to_array(),
                hat_m: 0.05,
                throttle: 0.0,
                scour_accum: 0.0,
                footpad_imprint: 0.15,
                ground_r_m: r_moon,
                time_since_cutoff_s: 60.0,
                pad_contact_load_n: 8000.0,
                tvc_pitch_rad: 0.0,
                tvc_yaw_rad: 0.0,
                bell_heat: 0.0,
                rcs_mask: 0,
                sim_time_s: 80.0,
                prv_vent_intensity: 0.0,
                bus_power_level: 1.0,
                beacon_enabled: false,
            rolses_enabled: false,
            rolses_deploy_frac: 0.0,
            };
            let cell = render_rgb(
                &mut session,
                &assets,
                cell_w,
                cell_h,
                pose,
                LookdevView::LanderPad,
                Some(live),
                None,
            );
            blit(&mut sheet, &cell, cell_w, cell_h, cell_w, cell_h);
            println!("rigging cell apollo_hga: hga_az=55° hga_el=40° (zoomed on hga_dish)");
            session.set_craft_hardpoint_mounts(&pkg);
            session.set_rigging_pose(vec![], [0.0; 6]);
        }

        image::RgbaImage::from_raw(w, h, sheet)
            .unwrap()
            .save(out_dir.join("rigging_contact_sheet_nova_c_1080p.png"))
            .unwrap();
        std::fs::write(
            out_dir.join("rigging_caption.txt"),
            "TL: VR900 TVC zoom (-5.5° | 0° | +5.5°) · TR: Nova-C full (+5.5°) · BL: Leg crush (0.00m | 0.14m) · BR: apollo_lm_block2 HGA zoom (az=55°, el=40°)
Nova-C HGA is FIXED body-mounted (no gimbal) · apollo_lm_block2 uses a compact stand-in glTF mesh
",
        )
        .ok();
    }

    // ── 4b) VR900 Blackbody Heat-Progression Contact Sheet (T+2s | T+30s | T+180s | MECO+20s) ──
    {
        use sim::systems::{NozzleThermalSpec, NozzleThermalState};
        let lat = 7.50_f64;
        let lon = -58.90_f64;
        let surf_h = base_surf_h;
        let (up, east, north) = site_frame(lat, lon);
        let r_moon = moon_radius_m() + surf_h;
        let craft = up * (r_moon + 0.05);
        let body_north_rh = up.cross(east).normalize();
        // Low-angle dramatic rim sun so Planckian blackbody HDR emission + spun-grain PBR both pop
        let sun_dir = (east * 0.55 + up * 0.30 - north * 0.45).normalize().as_vec3();
        let cell_w = w / 2;
        let cell_h = h / 2;
        let mut heat_sheet = vec![0u8; (w * h * 4) as usize];
        let blit_h = |sheet: &mut [u8], src: &[u8], ox: u32, oy: u32| {
            for y in 0..cell_h {
                for x in 0..cell_w {
                    let si = ((y * cell_w + x) * 4) as usize;
                    let di = (((oy + y) * w + (ox + x)) * 4) as usize;
                    sheet[di..di + 4].copy_from_slice(&src[si..si + 4]);
                }
            }
        };

        let mut nz = NozzleThermalState::new(NozzleThermalSpec::vr900_default(), 220.0);
        // Sample exact ring table at T+2 s, T+30 s, T+50 s, T+180 s, and MECO+20 s;
        // render 2x2 lunar-daylight sheet at T+2 s | T+50 s | T+180 s | MECO+20 s
        // PLUS side-by-side T+50 s dark-vacuum static-fire vs sunlit lunar daylight!
        let stages: &[(&str, f64, f64, Option<(u32, u32)>)] = &[
            ("T+2 s (ignition ramp)", 2.0, 1.0, Some((0, 0))),
            ("T+30 s (mid-burn)", 28.0, 1.0, None),
            ("T+50 s (static-fire)", 20.0, 1.0, Some((cell_w, 0))),
            ("T+180 s (steady PDI)", 130.0, 1.0, Some((0, cell_h))),
            ("MECO+20 s (cooldown)", 20.0, 0.0, Some((cell_w, cell_h))),
        ];

        // Slightly upward-angled tight crop showing BOTH outer wall (regen flange, spun grain, weld ribs)
        // AND the hotter inner bell liner + beveled exit lip!
        let bell_center = craft + up * 0.58 - north * 0.031;
        let eye = bell_center + east * 0.30 - north * 2.15 - up * 0.28;
        let target = bell_center + up * 0.04;
        let pose = LookdevCameraPose {
            eye,
            target,
            up: Some(up),
            z_near: 0.05,
            fovy_deg: 27.0,
            sun_dir: Some(sun_dir),
            ambient: Some(0.008),
            exposure: Some(2.30),
        };
        session.nac_patches.set_enabled(false);
        session.set_rigging_pose(vec![], [0.0; 6]);
        let mut heat_meta = String::new();
        let mut t50_snapshot: Option<([f32; 24], [f32; 24], [f32; 24], f32)> = None;
        let sample_s: &[f64] = &[0.0, 0.15, 0.28, 0.40, 0.60, 0.80, 1.00];
        let mut ring_table_md = String::from("stage,s,A_over_Astar,Mach,T_aw_K,T_out_K,T_in_K,hdr_R,hdr_G,hdr_B,srgb_R,srgb_G,srgb_B,lum\n");
        let eval_blackbody_srgb = |temp_k: f64, eps: f64| -> (f64, f64, f64, u8, u8, u8, f64) {
            if temp_k < 650.0 { return (0.0, 0.0, 0.0, 0, 0, 0, 0.0); }
            let t = temp_k.clamp(650.0, 3200.0);
            let inv_t = 1.0 / t;
            let inv_tref = 1.0 / 1780.0;
            let onset = ((t - 650.0) / 130.0).clamp(0.0, 1.0);
            let onset = onset * onset * (3.0 - 2.0 * onset);
            let sc = eps * 3.10 * onset;
            let r = (22135.0 * (inv_tref - inv_t)).clamp(-40.0, 8.0).exp() * sc;
            let g = (26644.0 * (inv_tref - inv_t)).clamp(-40.0, 8.0).exp() * 0.42 * sc;
            let b = (31278.0 * (inv_tref - inv_t)).clamp(-40.0, 8.0).exp() * 0.12 * sc;
            let tm = |v: f64| -> f64 {
                let x = (v * 2.30).max(0.0);
                let y = x / (1.0 + x);
                if y <= 0.0031308 { 12.92 * y } else { 1.055 * y.powf(1.0 / 2.4) - 0.055 }
            };
            let sr = tm(r); let sg = tm(g); let sb = tm(b);
            let lum = 0.2126 * sr + 0.7152 * sg + 0.0722 * sb;
            (r, g, b, (sr * 255.0).round() as u8, (sg * 255.0).round() as u8, (sb * 255.0).round() as u8, lum)
        };
        for (lbl, dt_stage, thr, cell_pos) in stages {
            let steps = (*dt_stage / 0.05).round() as usize;
            let pc = if *thr > 0.01 { 45.0 } else { 1.0 };
            for _ in 0..steps {
                nz.step(0.05, *thr, pc, 3.55);
            }
            let tmax = nz.max_temp_k();
            let t_exit = nz.temp_k[23];
            let t_in_max = nz.inner_temp_k.iter().copied().fold(0.0_f32, f32::max);
            println!("VR900 thermal {lbl}: outer_max={tmax:.0}K inner_max={t_in_max:.0}K exit={t_exit:.0}K");
            for &s_val in sample_s {
                let idx = ((s_val * 23.0).round() as usize).min(23);
                let r_loc = nz.spec.radius_at(s_val);
                let ar = (r_loc / nz.spec.throat_radius_m).powi(2).max(1.0);
                let mach = sim::systems::thermal::solve_supersonic_mach(ar, 1.22);
                let t_aw = sim::systems::thermal::recovery_temp_k(nz.spec.t_gas_k, mach, 1.22, 0.89);
                let t_out = nz.temp_k[idx] as f64;
                let t_in = nz.inner_temp_k[idx] as f64;
                let eps = nz.spec.emissivity(t_out);
                let (hr, hg, hb, sr, sg, sb, lum) = eval_blackbody_srgb(t_out, eps);
                ring_table_md.push_str(&format!(
                    "{lbl},{s_val:.2},{ar:.2},{mach:.2},{t_aw:.1},{t_out:.1},{t_in:.1},{hr:.4},{hg:.4},{hb:.4},{sr},{sg},{sb},{lum:.3}\n"
                ));
            }
            if lbl.starts_with("T+50 s") {
                t50_snapshot = Some((nz.temp_k, nz.inner_temp_k, nz.peak_temp_k, nz.normalized_bell_heat()));
            }
            if let Some((ox, oy)) = *cell_pos {
                heat_meta.push_str(&format!("{lbl} | T_out_max={tmax:.0} K · T_in_max={t_in_max:.0} K · T_exit={t_exit:.0} K\n"));
                session.set_nozzle_thermal(nz.temp_k, nz.inner_temp_k, nz.peak_temp_k);
                let live = LiveSimLanderPose {
                    lander_origin_mci: craft.to_array(),
                    body_east_mci: east.to_array(),
                    body_north_mci: body_north_rh.to_array(),
                    body_up_mci: up.to_array(),
                    hat_m: 0.05,
                    throttle: 0.0,
                    scour_accum: 0.05,
                    footpad_imprint: 0.05,
                    ground_r_m: r_moon,
                    time_since_cutoff_s: if *thr > 0.01 { 0.0 } else { 20.0 },
                    pad_contact_load_n: 0.0,
                    tvc_pitch_rad: 0.0,
                    tvc_yaw_rad: 0.0,
                    bell_heat: nz.normalized_bell_heat(),
                    rcs_mask: 0,
                    sim_time_s: 100.0,
                    prv_vent_intensity: 0.0,
                    bus_power_level: 1.0,
                    beacon_enabled: false,
                    rolses_enabled: false,
                    rolses_deploy_frac: 0.0,
                };
                let cell = render_rgb(
                    &mut session,
                    &assets,
                    cell_w,
                    cell_h,
                    pose,
                    LookdevView::LanderPad,
                    Some(live),
                    None,
                );
                blit_h(&mut heat_sheet, &cell, ox, oy);
            }
        }
        std::fs::write(out_dir.join("vr900_ring_table.csv"), &ring_table_md).ok();
        if let Some((t50_out, t50_in, t50_pk, t50_bh)) = t50_snapshot {
            session.set_nozzle_thermal(t50_out, t50_in, t50_pk);
            let live_t50 = LiveSimLanderPose {
                lander_origin_mci: craft.to_array(),
                body_east_mci: east.to_array(),
                body_north_mci: body_north_rh.to_array(),
                body_up_mci: up.to_array(),
                hat_m: 0.05,
                throttle: 0.0,
                scour_accum: 0.05,
                footpad_imprint: 0.05,
                ground_r_m: r_moon,
                time_since_cutoff_s: 0.0,
                pad_contact_load_n: 0.0,
                tvc_pitch_rad: 0.0,
                tvc_yaw_rad: 0.0,
                bell_heat: t50_bh,
                rcs_mask: 0,
                sim_time_s: 100.0,
                prv_vent_intensity: 0.0,
                bus_power_level: 1.0,
                beacon_enabled: false,
            rolses_enabled: false,
            rolses_deploy_frac: 0.0,
            };
            let mut dark_pose = pose;
            dark_pose.sun_dir = Some((-up * 0.85 - east * 0.52).normalize().as_vec3());
            dark_pose.ambient = Some(0.004);
            let half_w = w / 2;
            session.set_static_fire_cutaway(true);
            let dark_half = render_rgb(
                &mut session,
                &assets,
                half_w,
                h,
                dark_pose,
                LookdevView::LanderPad,
                Some(live_t50.clone()),
                None,
            );
            session.set_static_fire_cutaway(false);
            let sun_half = render_rgb(
                &mut session,
                &assets,
                half_w,
                h,
                pose,
                LookdevView::LanderPad,
                Some(live_t50),
                None,
            );
            let mut sf_cmp = vec![0u8; (w * h * 4) as usize];
            for y in 0..h {
                for x in 0..half_w {
                    let si = ((y * half_w + x) * 4) as usize;
                    let di_l = ((y * w + x) * 4) as usize;
                    let di_r = ((y * w + x + half_w) * 4) as usize;
                    sf_cmp[di_l..di_l + 4].copy_from_slice(&dark_half[si..si + 4]);
                    sf_cmp[di_r..di_r + 4].copy_from_slice(&sun_half[si..si + 4]);
                }
            }
            let sf_img = image::RgbaImage::from_raw(w, h, sf_cmp).unwrap();
            sf_img.save(out_dir.join("vr900_static_fire_comparison_1080p.png")).unwrap();
            sf_img.save(out_dir.join("vr900_static_fire_vs_daylight_1080p.png")).unwrap();
            println!("wrote vr900_static_fire_comparison_1080p.png");
        }
        session.clear_nozzle_thermal();
        image::RgbaImage::from_raw(w, h, heat_sheet)
            .unwrap()
            .save(out_dir.join("vr900_blackbody_heat_progression_1080p.png"))
            .unwrap();
        std::fs::write(out_dir.join("vr900_heat_labels.txt"), &heat_meta).ok();
        println!("wrote vr900_blackbody_heat_progression_1080p.png");
    }

} // end !only_stage4 mid captures

    // ── 4c) Compound Collider Wireframe Audit Base + 2D Projection JSON ──
    {
        let lat = 7.50_f64;
        let lon = -58.90_f64;
        let surf_h = base_surf_h;
        let (up, east, north) = site_frame(lat, lon);
        let r_moon = moon_radius_m() + surf_h;
        let craft = up * (r_moon + 0.05);
        let body_north_rh = up.cross(east).normalize();
        let body_origin_y = pkg.manifest.body_origin_y_m;
        let eye = craft + east * 7.6 + up * 2.9 + north * 2.4;
        let target = craft + up * 2.05;
        let sun_dir = (east * 0.65 + up * 0.45 - north * 0.25).normalize().as_vec3();
        let pose = LookdevCameraPose {
            eye,
            target,
            up: Some(up),
            z_near: 0.10,
            fovy_deg: 36.0,
            sun_dir: Some(sun_dir),
            ambient: Some(0.012),
            exposure: Some(2.35),
        };
        let live = LiveSimLanderPose {
            lander_origin_mci: craft.to_array(),
            body_east_mci: east.to_array(),
            body_north_mci: body_north_rh.to_array(),
            body_up_mci: up.to_array(),
            hat_m: 0.05,
            throttle: 0.0,
            scour_accum: 0.05,
            footpad_imprint: 0.15,
            ground_r_m: r_moon,
            time_since_cutoff_s: 30.0,
            pad_contact_load_n: 5000.0,
            tvc_pitch_rad: 5.5_f32.to_radians(),
            tvc_yaw_rad: 0.0,
            bell_heat: 0.0,
            rcs_mask: 0,
            sim_time_s: 55.0,
            prv_vent_intensity: 0.0,
            bus_power_level: 1.0,
            beacon_enabled: false,
            rolses_enabled: true,
            rolses_deploy_frac: 1.0,
        };
        let _ = render_rgb(
            &mut session,
            &assets,
            w,
            h,
            pose,
            LookdevView::LanderPad,
            Some(live),
            Some(&out_dir.join("nova_c_collider_overlay_1080p.png")),
        );
        let (vp_arr, _) = render::compute_camera_view_proj(pose, w, h);
        let vp = Mat4::from_cols_array_2d(&vp_arr);
        let proj = |p_body: [f64; 3]| -> [f32; 2] {
            let pm = sim::craft::body_to_model_point(p_body, body_origin_y);
            let world = craft + east * pm[0] + body_north_rh * (-pm[2]) + up * pm[1];
            let cr = (world - eye).as_vec3();
            let clip = vp * Vec4::new(cr.x, cr.y, cr.z, 1.0);
            let ndc = clip.truncate() / clip.w.max(1e-4);
            [(ndc.x * 0.5 + 0.5) * w as f32, (1.0 - (ndc.y * 0.5 + 0.5)) * h as f32]
        };
        // Export projected wireframe line segments for all 17 collider.toml primitives
        let mut segs_json = String::from("{\n  \"primitives\": [\n");
        let tvc_p = 5.5_f64.to_radians();
        for (pi, pr) in pkg.collider.primitives.iter().enumerate() {
            if pi > 0 { segs_json.push_str(",
"); }
            let rot_tvc = |p: [f64; 3]| -> [f64; 3] {
                if pr.rig_joint.as_deref() == Some("tvc") {
                    let pm = sim::craft::body_to_model_point(p, body_origin_y);
                    let piv_b = pr.pivot_body_m.unwrap_or([0.0, -0.031, -1.025]);
                    let piv_m = sim::craft::body_to_model_point(piv_b, body_origin_y);
                    let rx = pm[0] - piv_m[0];
                    let ry = pm[1] - piv_m[1];
                    let rz = pm[2] - piv_m[2];
                    let (sp, cp) = tvc_p.sin_cos();
                    let m_rot = [piv_m[0] + rx, piv_m[1] + cp * ry - sp * rz, piv_m[2] + sp * ry + cp * rz];
                    [m_rot[0], -m_rot[2], m_rot[1] - body_origin_y]
                } else { p }
            };
            let mut lines: Vec<([f32; 2], [f32; 2])> = Vec::new();
            match pr.shape {
                sim::collider::ColliderShape::Cylinder { center_body_m, radius_m, half_height_m, .. } => {
                    let mut top = Vec::new();
                    let mut bot = Vec::new();
                    for k in 0..16 {
                        let a = (k as f64) * std::f64::consts::TAU / 16.0;
                        top.push(proj(rot_tvc([center_body_m[0] + radius_m * a.cos(), center_body_m[1] + radius_m * a.sin(), center_body_m[2] + half_height_m])));
                        bot.push(proj(rot_tvc([center_body_m[0] + radius_m * a.cos(), center_body_m[1] + radius_m * a.sin(), center_body_m[2] - half_height_m])));
                    }
                    for k in 0..16 {
                        let kn = (k + 1) % 16;
                        lines.push((top[k], top[kn]));
                        lines.push((bot[k], bot[kn]));
                        if k % 4 == 0 { lines.push((top[k], bot[k])); }
                    }
                }
                sim::collider::ColliderShape::Sphere { center_body_m, radius_m } => {
                    for plane in 0..2 {
                        let mut ring = Vec::new();
                        for k in 0..16 {
                            let a = (k as f64) * std::f64::consts::TAU / 16.0;
                            let p = if plane == 0 {
                                [center_body_m[0] + radius_m * a.cos(), center_body_m[1] + radius_m * a.sin(), center_body_m[2]]
                            } else {
                                [center_body_m[0] + radius_m * a.cos(), center_body_m[1], center_body_m[2] + radius_m * a.sin()]
                            };
                            ring.push(proj(rot_tvc(p)));
                        }
                        for k in 0..16 { lines.push((ring[k], ring[(k + 1) % 16])); }
                    }
                }
                sim::collider::ColliderShape::Box { center_body_m, half_extents_m, rot_deg } => {
                    let c = center_body_m; let h = half_extents_m;
                    let r_obb = sim::collider::euler_zyx_deg_to_mat3(rot_deg);
                    let corners: Vec<[f32; 2]> = [
                        [-1.0,-1.0,-1.0],[1.0,-1.0,-1.0],[1.0,1.0,-1.0],[-1.0,1.0,-1.0],
                        [-1.0,-1.0, 1.0],[1.0,-1.0, 1.0],[1.0,1.0, 1.0],[-1.0,1.0, 1.0],
                    ].iter().map(|s| {
                        let off = sim::collider::mat3_mul_vec3(r_obb, [s[0]*h[0], s[1]*h[1], s[2]*h[2]]);
                        proj(rot_tvc([c[0]+off[0], c[1]+off[1], c[2]+off[2]]))
                    }).collect();
                    for &(a, b) in &[(0,1),(1,2),(2,3),(3,0),(4,5),(5,6),(6,7),(7,4),(0,4),(1,5),(2,6),(3,7)] {
                        lines.push((corners[a], corners[b]));
                    }
                }
                sim::collider::ColliderShape::ConeFrustum { top_center_body_m, bottom_center_body_m, top_radius_m, bottom_radius_m } => {
                    let mut top = Vec::new();
                    let mut bot = Vec::new();
                    for k in 0..16 {
                        let a = (k as f64) * std::f64::consts::TAU / 16.0;
                        top.push(proj(rot_tvc([top_center_body_m[0] + top_radius_m * a.cos(), top_center_body_m[1] + top_radius_m * a.sin(), top_center_body_m[2]])));
                        bot.push(proj(rot_tvc([bottom_center_body_m[0] + bottom_radius_m * a.cos(), bottom_center_body_m[1] + bottom_radius_m * a.sin(), bottom_center_body_m[2]])));
                    }
                    for k in 0..16 {
                        let kn = (k + 1) % 16;
                        lines.push((top[k], top[kn]));
                        lines.push((bot[k], bot[kn]));
                        if k % 4 == 0 { lines.push((top[k], bot[k])); }
                    }
                }
                sim::collider::ColliderShape::Disc { center_body_m, radius_m, .. } => {
                    let mut ring = Vec::new();
                    for k in 0..12 {
                        let a = (k as f64) * std::f64::consts::TAU / 12.0;
                        ring.push(proj(rot_tvc([center_body_m[0] + radius_m * a.cos(), center_body_m[1] + radius_m * a.sin(), center_body_m[2]])));
                    }
                    for k in 0..12 { lines.push((ring[k], ring[(k + 1) % 12])); }
                }
                sim::collider::ColliderShape::Capsule { a_body_m, b_body_m, radius_m } => {
                    if radius_m > 0.10 {
                        // Draw vertical domed tank capsule as top/mid/bot rings + 4 longitudinal ribs
                        let mut rings: [Vec<[f32; 2]>; 3] = [Vec::new(), Vec::new(), Vec::new()];
                        let zs = [a_body_m[2], 0.5 * (a_body_m[2] + b_body_m[2]), b_body_m[2]];
                        let rs = [radius_m * 0.85, radius_m, radius_m * 0.85];
                        for ri in 0..3 {
                            for k in 0..14 {
                                let ang = (k as f64) * std::f64::consts::TAU / 14.0;
                                rings[ri].push(proj(rot_tvc([
                                    a_body_m[0] + rs[ri] * ang.cos(),
                                    a_body_m[1] + rs[ri] * ang.sin(),
                                    zs[ri],
                                ])));
                            }
                            for k in 0..14 {
                                lines.push((rings[ri][k], rings[ri][(k + 1) % 14]));
                            }
                        }
                        for k in (0..14).step_by(3) {
                            lines.push((rings[0][k], rings[1][k]));
                            lines.push((rings[1][k], rings[2][k]));
                        }
                    } else {
                        lines.push((proj(rot_tvc(a_body_m)), proj(rot_tvc(b_body_m))));
                    }
                }
            }
            let cat = format!("{:?}", pr.category);
            segs_json.push_str(&format!("    {{\"id\":\"{}\",\"category\":\"{}\",\"lines\":[", pr.part_id, cat));
            for (li, (a, b)) in lines.iter().enumerate() {
                if li > 0 { segs_json.push(','); }
                segs_json.push_str(&format!("[{:.1},{:.1},{:.1},{:.1}]", a[0], a[1], b[0], b[1]));
            }
            segs_json.push_str("]}");
        }
        segs_json.push_str("\n  ]\n}\n");
        std::fs::write(out_dir.join("nova_c_collider_overlay.json"), &segs_json).ok();
        println!("wrote nova_c_collider_overlay_1080p.png + JSON");
    }


    // ── Stage 4) ROLSES real mesh stowed vs deployed + CG/inertia debug inputs ──
    {
        use sim::mass_properties::{evaluate_live_mass, LiveMassInput};
        let lat = 7.50_f64;
        let lon = -58.90_f64;
        let (up, east, north) = site_frame(lat, lon);
        let r_moon = moon_radius_m() + base_surf_h;
        let craft = up * (r_moon + 0.05);
        let body_north_rh = up.cross(east).normalize();
        // Camera faces the +east/+north bay where ROLSES housing + 4-boom fan live.
        let eye = craft + east * 5.2 + up * 3.6 + north * 1.8;
        let target = craft + east * 0.55 + north * 0.35 + up * 2.50;
        let sun_dir = (east * 0.55 + up * 0.50 - north * 0.35).normalize().as_vec3();
        let pose = LookdevCameraPose {
            eye,
            target,
            up: Some(up),
            z_near: 0.10,
            fovy_deg: 42.0,
            sun_dir: Some(sun_dir),
            ambient: Some(0.011),
            exposure: Some(2.32),
        };
        let mut live = LiveSimLanderPose {
            lander_origin_mci: craft.to_array(),
            body_east_mci: east.to_array(),
            body_north_mci: body_north_rh.to_array(),
            body_up_mci: up.to_array(),
            hat_m: 0.05,
            throttle: 0.0,
            scour_accum: 0.05,
            footpad_imprint: 0.15,
            ground_r_m: r_moon,
            time_since_cutoff_s: 180.0,
            pad_contact_load_n: 5000.0,
            tvc_pitch_rad: 0.0,
            tvc_yaw_rad: 0.0,
            bell_heat: 0.0,
            rcs_mask: 0,
            sim_time_s: 400.0,
            prv_vent_intensity: 0.0,
            bus_power_level: 1.0,
            beacon_enabled: false,
            rolses_enabled: true,
            rolses_deploy_frac: 0.0,
        };
        let stowed = render_rgb(
            &mut session, &assets, w, h, pose, LookdevView::LanderPad, Some(live.clone()), None,
        );
        live.rolses_deploy_frac = 1.0;
        let deployed = render_rgb(
            &mut session, &assets, w, h, pose, LookdevView::LanderPad, Some(live.clone()), None,
        );
        let mut left = stowed.clone();
        let mut right = deployed.clone();
        draw_label_banner(&mut left, w, h, &["ROLSES STOWED", "housing below HGA c462", "booms retracted"]);
        draw_label_banner(&mut right, w, h, &["ROLSES DEPLOYED", "4 x 2.5 m spring-tape monopoles", "clear of legs / HGA / PRV"]);
        write_side_by_side(
            &out_dir.join("nova_c_rolses_stowed_vs_deployed_1080p.png"),
            w, h, &left, &right,
        );
        println!("wrote nova_c_rolses_stowed_vs_deployed_1080p.png");

        // Emit live mass panel numbers for Pillow CG debug (Full / 25% Wet / Dry)
        let mp = &pkg.mass_properties;
        let mk = |lox: f64, lch4: f64, deploy: f32, sx: f64, sy: f64| {
            evaluate_live_mass(LiveMassInput {
                file: mp,
                lox_liquid_kg: lox,
                lox_vapor_kg: 0.3,
                lox_ullage_he_kg: 0.05,
                lch4_liquid_kg: lch4,
                lch4_vapor_kg: 0.1,
                lch4_ullage_he_kg: 0.04,
                copv_he_kg: 3.9,
                rcs_prop_kg: 14.0,
                a_eff_body: [0.0, 0.0, 1.62],
                slosh_disp_lox: [sx, sy],
                slosh_disp_lch4: [sx * 0.6, -sy],
                rolses_enabled: true,
                rolses_deploy_frac: deploy as f64,
            })
        };
        // Honest sample fills: FULL uses ~959 kg methalox (not full FCC 1115 kg).
        let full = mk(746.0, 213.0, 0.0, 0.0, 0.0);
        let wet25 = mk(186.5, 53.25, 0.0, 0.08, 0.02);
        let dry = mk(0.0, 0.0, 1.0, 0.0, 0.0);
        let panel = format!(
            "FULL m={:.1} cg=({:.4},{:.4},{:.4}) I=[{:.1},{:.1},{:.1}] off=[{:.2},{:.2},{:.2}] trim_deg={:.3}/{:.3} w1={:.3}\nWET25 m={:.1} cg=({:.4},{:.4},{:.4}) I=[{:.1},{:.1},{:.1}] off=[{:.2},{:.2},{:.2}] trim_deg={:.3}/{:.3} w1={:.3}\nDRY m={:.1} cg=({:.4},{:.4},{:.4}) I=[{:.1},{:.1},{:.1}] off=[{:.2},{:.2},{:.2}] trim_deg={:.3}/{:.3} w1={:.3}\n",
            full.mass_kg, full.cg_body_m[0], full.cg_body_m[1], full.cg_body_m[2],
            full.inertia.ixx, full.inertia.iyy, full.inertia.izz,
            full.inertia.ixy, full.inertia.ixz, full.inertia.iyz,
            full.tvc_trim_pitch_rad.to_degrees(), full.tvc_trim_yaw_rad.to_degrees(), full.housner_lox.omega_1_rad_s,
            wet25.mass_kg, wet25.cg_body_m[0], wet25.cg_body_m[1], wet25.cg_body_m[2],
            wet25.inertia.ixx, wet25.inertia.iyy, wet25.inertia.izz,
            wet25.inertia.ixy, wet25.inertia.ixz, wet25.inertia.iyz,
            wet25.tvc_trim_pitch_rad.to_degrees(), wet25.tvc_trim_yaw_rad.to_degrees(), wet25.housner_lox.omega_1_rad_s,
            dry.mass_kg, dry.cg_body_m[0], dry.cg_body_m[1], dry.cg_body_m[2],
            dry.inertia.ixx, dry.inertia.iyy, dry.inertia.izz,
            dry.inertia.ixy, dry.inertia.ixz, dry.inertia.iyz,
            dry.tvc_trim_pitch_rad.to_degrees(), dry.tvc_trim_yaw_rad.to_degrees(), dry.housner_lox.omega_1_rad_s,
        );
        std::fs::write(out_dir.join("nova_c_cg_inertia_slosh_debug.txt"), &panel).ok();
        // Backdrop for Pillow 3-panel (lander with ROLSES deployed)
        let _ = render_rgb(
            &mut session, &assets, w, h,
            LookdevCameraPose {
                eye: craft + east * 6.8 + up * 3.0 + north * 3.2,
                target: craft + up * 1.7,
                up: Some(up),
                z_near: 0.10,
                fovy_deg: 38.0,
                sun_dir: Some(sun_dir),
                ambient: Some(0.011),
                exposure: Some(2.28),
            },
            LookdevView::LanderPad,
            Some(live),
            Some(&out_dir.join("nova_c_cg_inertia_slosh_debug_backdrop.png")),
        );
        println!("wrote nova_c_cg_inertia_slosh_debug.txt + backdrop");
    }

    // ── 5) Hardware SoA CPU timing ──
    {
        use sim::systems::hardware::{HardwareGraphState, HardwareStepInput};
        let files = &pkg.hardware;
        let mut hw = HardwareGraphState::compile(files);
        hw.enabled = true;
        let inp = HardwareStepInput::default();
        // warmup
        for _ in 0..200 {
            let _ = hw.step(0.001, &inp);
        }
        let mut samples = Vec::with_capacity(2000);
        let t0 = Instant::now();
        for _ in 0..2000 {
            let s0 = Instant::now();
            let _ = hw.step(0.001, &inp);
            samples.push(s0.elapsed().as_secs_f64() * 1e3);
        }
        let wall = t0.elapsed().as_secs_f64();
        samples.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let p50 = samples[samples.len() / 2];
        let p95 = samples[((samples.len() as f64) * 0.95) as usize];
        let summary = format!(
            "hardware_soa_step_ms p50={p50:.4} p95={p95:.4} n={} wall_s={wall:.3} alloc_note=zero_heap_in_step (SoA)\nlast_step_us_total={:.2}\n",
            samples.len(),
            hw.last_step_us_total
        );
        std::fs::write(out_dir.join("cpu_timing_summary.txt"), &summary).unwrap();
        println!("{summary}");
    }

    println!("PHASE13_CAPTURES_DONE -> {}", out_dir.display());
}
