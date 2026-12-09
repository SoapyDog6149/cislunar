//! Render one Phase 3 look-dev PNG (black sky, NASA heightfield, Nova-C, one sun).

use std::path::PathBuf;

use render::{
    render_lookdev_png, GraphicsBackend, LookdevRequest, QualityTier, TierSelection,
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
    let stride: u32 = args
        .next()
        .and_then(|s| s.parse().ok())
        .unwrap_or(1); // full 2 m NAC grid by default

    let req = LookdevRequest {
        assets_root: &assets,
        out_png: &out,
        width: 1280,
        height: 720,
        backend: GraphicsBackend::Dx12,
        tier_selection: TierSelection::Auto,
        manual_tier: QualityTier::Medium,
        terrain_stride: stride,
    };

    match render_lookdev_png(req) {
        Ok(settings) => {
            println!(
                "ok tier={} aniso={} msaa={} stride={} -> {}",
                settings.tier.as_str(),
                settings.aniso_max,
                settings.msaa_samples,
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
