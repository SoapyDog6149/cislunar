//! Phase 12 Stage 2 — Automated SLDEM2015 Baseline vs LROC NAC 1920x1080 DX12 Capture & Metric Audit.
//!
//! Renders side-by-side Baseline | NAC comparisons for every packed curated site across:
//!   - orbital (~100 km), 15 km PDI, 500 m approach, 10 m touchdown, border-seam zoom,
//!     and two opposing UTC sun epochs (proving live moving shadows with zero frozen ortho shadows).

use std::path::PathBuf;

use glam::DVec3;
use render::{
    GraphicsBackend, LookdevCameraPose, LookdevRequest, LookdevSession, LookdevView, QualityTier,
    TierSelection,
};

struct SiteSpec {
    site_id: &'static str,
    lat_deg: f64,
    lon_deg: f64,
    half_m: f64,
    surf_h_m: f64,
}

const PACKED_SITES: &[SiteSpec] = &[
    SiteSpec { site_id: "reiner_gamma", lat_deg: 7.50, lon_deg: -58.90, half_m: 2560.0, surf_h_m: -1758.1 },
    SiteSpec { site_id: "reiner_gamma_north", lat_deg: 8.20, lon_deg: -58.90, half_m: 1024.0, surf_h_m: -1704.5 },
    SiteSpec { site_id: "mare_tranquillitatis", lat_deg: 0.67, lon_deg: 23.47, half_m: 1024.0, surf_h_m: -1926.5 },
    SiteSpec { site_id: "tycho_crater", lat_deg: -43.31, lon_deg: -11.36, half_m: 1024.0, surf_h_m: -1546.9 },
];

fn site_frame(lat_deg: f64, lon_deg: f64) -> (DVec3, DVec3, DVec3) {
    let lat = lat_deg.to_radians();
    let lon = lon_deg.to_radians();
    let up = DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin()).normalize();
    let east = DVec3::new(-up.z, 0.0, up.x).normalize();
    let north = east.cross(up).normalize();
    (up, east, north)
}

fn render_rgb(
    session: &mut LookdevSession,
    assets: &PathBuf,
    w: u32,
    h: u32,
    pose: LookdevCameraPose,
    view: LookdevView,
    out_png: Option<&PathBuf>,
) -> Vec<u8> {
    let req = LookdevRequest {
        assets_root: assets,
        out_png: out_png.map(|p| p.as_path()),
        width: w,
        height: h,
        backend: GraphicsBackend::Dx12,
        tier_selection: TierSelection::Manual,
        manual_tier: QualityTier::High,
        terrain_stride: 1,
        view,
        camera_override: Some(pose),
        live_sim_pose: None,
    };
    let frame = session.render_frame(req).expect("render_frame");
    frame.rgba
}

fn write_side_by_side(path: &PathBuf, w: u32, h: u32, left_rgba: &[u8], right_rgba: &[u8]) {
    // Composite left half of Baseline + 2px divider + right half of NAC at 1920x1080
    let mut out = vec![0u8; (w * h * 4) as usize];
    let mid = w / 2;
    for y in 0..h {
        for x in 0..w {
            let idx = ((y * w + x) * 4) as usize;
            if x == mid || x + 1 == mid {
                out[idx] = 240;
                out[idx + 1] = 200;
                out[idx + 2] = 80;
                out[idx + 3] = 255;
            } else if x < mid {
                out[idx..idx + 4].copy_from_slice(&left_rgba[idx..idx + 4]);
            } else {
                out[idx..idx + 4].copy_from_slice(&right_rgba[idx..idx + 4]);
            }
        }
    }
    let img = image::RgbaImage::from_raw(w, h, out).expect("rgba image");
    img.save(path).expect("save side-by-side png");
}

fn analyze_rgba(rgba: &[u8]) -> (f64, f64, f64, f64) {
    let mut r_minus_b_sum = 0.0f64;
    let mut sunlit_n = 0usize;
    let mut blow_n = 0usize;
    let mut lums = Vec::new();
    for px in rgba.chunks_exact(4) {
        let r = px[0] as f64;
        let g = px[1] as f64;
        let b = px[2] as f64;
        let lum = 0.2126 * r + 0.7152 * g + 0.0722 * b;
        if lum > 35.0 {
            r_minus_b_sum += r - b;
            sunlit_n += 1;
            lums.push(lum);
            if lum >= 240.0 {
                blow_n += 1;
            }
        }
    }
    lums.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let p50 = lums.get(lums.len() / 2).copied().unwrap_or(0.0);
    let rb = if sunlit_n > 0 { r_minus_b_sum / sunlit_n as f64 } else { 0.0 };
    let blow_pct = if sunlit_n > 0 { 100.0 * blow_n as f64 / sunlit_n as f64 } else { 0.0 };
    let sunlit_pct = 100.0 * sunlit_n as f64 / (rgba.len() / 4).max(1) as f64;
    (p50, rb, blow_pct, sunlit_pct)
}

fn mean_abs_diff(a: &[u8], b: &[u8]) -> f64 {
    let mut sum = 0.0f64;
    let mut n = 0usize;
    for (pa, pb) in a.chunks_exact(4).zip(b.chunks_exact(4)) {
        for c in 0..3 {
            sum += (pa[c] as f64 - pb[c] as f64).abs();
            n += 1;
        }
    }
    sum / n.max(1) as f64
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let out_dir = PathBuf::from(
        args.get(1)
            .cloned()
            .unwrap_or_else(|| "logs/phase12_nac_captures".to_owned()),
    );
    std::fs::create_dir_all(&out_dir).expect("mkdir out_dir");
    let assets = PathBuf::from("assets");
    let (w, h) = args
        .get(2)
        .and_then(|s| s.split_once('x'))
        .and_then(|(ws, hs)| Some((ws.parse::<u32>().ok()?, hs.parse::<u32>().ok()?)))
        .unwrap_or((1920, 1080));

    let mut session = LookdevSession::new(
        &assets,
        GraphicsBackend::Dx12,
        TierSelection::Manual,
        QualityTier::High,
    )
    .expect("init LookdevSession");
    session.runtime_settings.instant_ev = true;
    session.runtime_settings.auto_ev = true;
    session.runtime_settings.fx_bloom = true;

    let mut summary_lines = Vec::new();
    summary_lines.push("site,shot,base_p50,nac_p50,nac_rb,nac_blow_pct,diff_dn".to_owned());

    for s in PACKED_SITES {
        // Point LookdevSession site env var so lookdev_site_deg() picks up this curated site!
        unsafe {
            std::env::set_var("NOVA_LOOKDEV_SITE", format!("{:.4},{:.4}", s.lat_deg, s.lon_deg));
        }

        let (up, east, north) = site_frame(s.lat_deg, s.lon_deg);
        let surf_h = s.surf_h_m;
        let center = up * (sim::constants::MOON_RADIUS_M + surf_h);
        let sun_east = (east * 0.88 + up * 0.34 + north * 0.32).normalize().as_vec3();
        let sun_west = (-east * 0.88 + up * 0.34 - north * 0.32).normalize().as_vec3();

        let shots: Vec<(&str, LookdevCameraPose, LookdevView)> = vec![
            (
                "orbital_100km",
                LookdevCameraPose {
                    eye: center + up * 100_000.0 - east * 35_000.0,
                    target: center,
                    up: Some(north),
                    z_near: 250.0,
                    fovy_deg: 46.0,
                    sun_dir: Some(sun_east),
                    ambient: Some(0.0083),
                    exposure: Some(2.40),
                },
                LookdevView::Orbital,
            ),
            (
                "pdi_15km",
                LookdevCameraPose {
                    eye: center + up * 15_000.0 - east * 12_000.0,
                    target: center,
                    up: Some(up),
                    z_near: 20.0,
                    fovy_deg: 44.0,
                    sun_dir: Some(sun_east),
                    ambient: Some(0.0083),
                    exposure: Some(2.40),
                },
                LookdevView::NearField,
            ),
            (
                "approach_500m",
                LookdevCameraPose {
                    eye: center + up * 500.0 - east * 420.0 - north * 180.0,
                    target: center + east * 80.0,
                    up: Some(up),
                    z_near: 1.0,
                    fovy_deg: 46.0,
                    sun_dir: Some(sun_east),
                    ambient: Some(0.0083),
                    exposure: Some(2.40),
                },
                LookdevView::CloseField,
            ),
            (
                "touchdown_10m",
                LookdevCameraPose {
                    // Phase 13: pitch slightly toward the horizon so black starry sky frames
                    // the lunar limb above the terrain (was aimed too low into the near field).
                    eye: center + up * 10.0 - east * 16.0 - north * 6.0,
                    target: center + east * 70.0 + up * 0.6,
                    up: Some(up),
                    z_near: 0.2,
                    fovy_deg: 48.0,
                    sun_dir: Some(sun_east),
                    ambient: Some(0.0083),
                    exposure: Some(2.40),
                },
                LookdevView::CloseField,
            ),
            (
                "border_seam_zoom",
                LookdevCameraPose {
                    eye: center + east * (s.half_m * 0.90) + up * 320.0 - north * 360.0,
                    target: center + east * (s.half_m * 0.92),
                    up: Some(up),
                    z_near: 1.0,
                    fovy_deg: 44.0,
                    sun_dir: Some(sun_east),
                    ambient: Some(0.0083),
                    exposure: Some(2.40),
                },
                LookdevView::CloseField,
            ),
            (
                "sun_epoch_opposing_west",
                LookdevCameraPose {
                    eye: center + up * 500.0 - east * 420.0 - north * 180.0,
                    target: center + east * 80.0,
                    up: Some(up),
                    z_near: 1.0,
                    fovy_deg: 46.0,
                    sun_dir: Some(sun_west),
                    ambient: Some(0.0083),
                    exposure: Some(2.40),
                },
                LookdevView::CloseField,
            ),
        ];

        for (shot_name, pose, view) in shots {
            // 1. Baseline (SLDEM2015 + WAC only)
            session.nac_patches.set_enabled(false);
            let base_rgba = render_rgb(&mut session, &assets, w, h, pose.clone(), view, None);

            // 2. LROC NAC enabled (R32Float residual DTM + single-channel BC4 + WAC chroma)
            session.nac_patches.set_enabled(true);
            let nac_full_path = out_dir.join(format!("{}_{}_nac.png", s.site_id, shot_name));
            let nac_rgba = render_rgb(
                &mut session,
                &assets,
                w,
                h,
                pose.clone(),
                view,
                Some(&nac_full_path),
            );

            let sbs_path = out_dir.join(format!("{}_{}_baseline_vs_nac.png", s.site_id, shot_name));
            write_side_by_side(&sbs_path, w, h, &base_rgba, &nac_rgba);

            let (bp50, _, _, _) = analyze_rgba(&base_rgba);
            let (np50, nrb, nblow, _) = analyze_rgba(&nac_rgba);
            let diff = mean_abs_diff(&base_rgba, &nac_rgba);
            let line = format!(
                "{},{},{:.1},{:.1},{:+.2},{:.2},{:.2}",
                s.site_id, shot_name, bp50, np50, nrb, nblow, diff
            );
            println!("CAPTURE {}", line);
            summary_lines.push(line);
        }
    }

    std::fs::write(out_dir.join("nac_capture_metrics.csv"), summary_lines.join("\n") + "\n")
        .expect("write metrics csv");
    println!("PHASE12_NAC_CAPTURES_DONE -> {}", out_dir.display());
}
