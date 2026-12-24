//! Render Phase 3 look-dev PNGs (near-field heightfield, 30 km descent, or orbital whole Moon).

use std::path::PathBuf;

use render::{
    render_lookdev_png, GraphicsBackend, LookdevCameraPose, LookdevRequest, LookdevView,
    QualityTier, TierSelection,
};

fn parse_size_env() -> (u32, u32) {
    if let Ok(s) = std::env::var("NOVA_LOOKDEV_SIZE") {
        let parts: Vec<&str> = s.split('x').collect();
        if parts.len() == 2 {
            if let (Ok(w), Ok(h)) = (parts[0].parse::<u32>(), parts[1].parse::<u32>()) {
                if w >= 64 && h >= 64 {
                    return (w, h);
                }
            }
        }
    }
    (1280, 720)
}

fn main() {
    let mut args = std::env::args().skip(1);
    let out = args
        .next()
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("target/lookdev_frame.png"));
    let assets = args
        .next()
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("assets"));
    let mode = args.next().unwrap_or_else(|| "near".into());
    let stride: u32 = args.next().and_then(|s| s.parse().ok()).unwrap_or(1);

    let (width, height) = parse_size_env();

    let mut camera_override: Option<LookdevCameraPose> = None;
    let view = match mode.as_str() {
        "orbital" | "orbit" | "globe" => LookdevView::Orbital,
        "earth" | "earth_limb" => LookdevView::EarthLimb,
        "close" | "near_close" | "low" => LookdevView::CloseField,
        "pad" | "lander" | "plume" => LookdevView::LanderPad,
        "pad_crosslit" | "crosslit" => LookdevView::LanderPadCrosslit,
        "boulder_field" | "boulders" => LookdevView::BoulderField,
        "descent_vfx" | "descent" | "vfx" => LookdevView::DescentVfx,
        "descent_pri_10m" | "pri_10m" => LookdevView::DescentPri10m,
        "descent_pri_2m" | "pri_2m" => LookdevView::DescentPri2m,
        "descent_pri_cutoff" | "pri_cutoff" => LookdevView::DescentPriCutoff,
        "footpad_closeup" | "closeup" => LookdevView::FootpadCloseup,
        "llo" | "low_orbit" | "lowlunar" => LookdevView::LowLunarOrbit,
        "lowsun_limb" | "orbital_lowsun" | "limb_lowsun" => LookdevView::LowSunLimb,
        "near_lowsun" | "lowsun" | "near15" => LookdevView::NearFieldLowSun,
        "near_lowsun_upright" | "lowsun_upright" => LookdevView::NearFieldLowSunUpright,
        "30km" | "alt_30km" => {
            // 30 km oblique approach view over Reiner Gamma (7.5 N, -58.9 E), 15 deg sun elevation.
            let lat = 7.5_f64.to_radians();
            let lon = (-58.9_f64).to_radians();
            let r_moon = 1_737_400.0_f64;
            let up = glam::DVec3::new(lat.cos() * lon.cos(), lat.sin(), lat.cos() * lon.sin());
            let east = glam::DVec3::new(-up.z, 0.0, up.x).normalize();
            let north = up.cross(east);
            let eye = up * (r_moon + 30_000.0);
            let target = up * r_moon - east * 24_000.0 + north * 42_000.0;
            let elev = 15.0_f64.to_radians();
            let side = (-east * 8.0 + north * 16.0).normalize();
            let sun_dir = (up * elev.sin() + side * elev.cos()).as_vec3();
            eprintln!(
                "30km view: alt=30.0km nadir_tile_lod=H(L8,41.6m/px)/A(L7,83.3m/px) midframe_60km_lod=H(L6,166.6m/px)/A(L6,166.6m/px)"
            );
            camera_override = Some(LookdevCameraPose {
                eye,
                target,
                up: Some(up),
                z_near: 50.0,
                fovy_deg: 48.0,
                sun_dir: Some(sun_dir),
                ambient: Some(0.0083),
                exposure: Some(render::vfx::unified_surface_exposure(elev as f32)),
            });
            LookdevView::NearField
        }
        _ => LookdevView::NearField,
    };

    let req = LookdevRequest {
        assets_root: &assets,
        out_png: Some(&out),
        width,
        height,
        backend: GraphicsBackend::Dx12,
        tier_selection: TierSelection::Manual,
        manual_tier: std::env::var("NOVA_LOOKDEV_TIER")
            .ok()
            .and_then(|s| QualityTier::parse(&s))
            .unwrap_or(QualityTier::Medium),
        terrain_stride: stride,
        view,
        camera_override,
        live_sim_pose: None,
    };

    match render_lookdev_png(req) {
        Ok(settings) => {
            println!(
                "ok view={mode:?} size={}x{} tier={} stride={} -> {}",
                width,
                height,
                settings.tier.as_str(),
                stride,
                out.display()
            );
        }
        Err(e) => {
            eprintln!("lookdev_frame failed: {e}");
            std::process::exit(1);
        }
    }
}
