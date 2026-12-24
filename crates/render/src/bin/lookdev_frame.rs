//! Render Phase 3 look-dev PNGs (near-field heightfield or orbital whole Moon).

use std::path::PathBuf;

use render::{
    render_lookdev_png, GraphicsBackend, LookdevRequest, LookdevView, QualityTier, TierSelection,
};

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
        _ => LookdevView::NearField,
    };

    let req = LookdevRequest {
        assets_root: &assets,
        out_png: Some(&out),
        width: 1280,
        height: 720,
        backend: GraphicsBackend::Dx12,
        tier_selection: TierSelection::Manual,
        // Optional tier override for look-dev checks (low|medium|high).
        manual_tier: std::env::var("NOVA_LOOKDEV_TIER")
            .ok()
            .and_then(|s| QualityTier::parse(&s))
            .unwrap_or(QualityTier::Medium),
        terrain_stride: stride,
        view,
        camera_override: None,
        live_sim_pose: None,
    };

    match render_lookdev_png(req) {
        Ok(settings) => {
            println!(
                "ok view={mode:?} tier={} stride={} -> {}",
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
