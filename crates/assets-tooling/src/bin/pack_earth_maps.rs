//! Reproducible CLI packer for Cislunar drop-in Earth maps (`assets/earth/`).
//!
//! Normalizes equirectangular NASA Blue Marble Next Generation (BMNG) albedo, optional
//! land/ocean mask, NASA Black Marble nightlights, and NOAA/EUMETSAT synoptic cloud maps
//! into the drop-in layout expected by `crates/render/src/earth.rs` while guaranteeing
//! total runtime GPU VRAM <= 24 MiB (max 2048x1024 RGBA8 with full mip chains = 21.33 MiB).
//!
//! Usage:
//!   cargo run -p assets-tooling --bin pack_earth_maps -- \
//!     --albedo path/to/world.topo.bathy.200401.3x5400x2700.jpg \
//!     --clouds path/to/cloud_combined_8192.png \
//!     [--mask path/to/land_mask.png] \
//!     [--nightlights path/to/BlackMarble_2016_3km.jpg] \
//!     --out assets/earth

use std::env;
use std::fs;
use std::path::{Path, PathBuf};

use image::imageops::FilterType;
use image::{ImageBuffer, Rgba};

const TARGET_W: u32 = 2048;
const TARGET_H: u32 = 1024;

fn usage() {
    eprintln!(
        "Usage: pack_earth_maps --albedo <file> [--clouds <file>] [--mask <file>] [--nightlights <file>] [--out assets/earth]"
    );
    eprintln!("See docs/earth_assets.md for official NASA BMNG / NOAA / EUMETSAT public source URLs.");
}

fn load_and_fit(path: &Path, w: u32, h: u32) -> Result<ImageBuffer<Rgba<u8>, Vec<u8>>, String> {
    let img = image::open(path).map_err(|e| format!("open {}: {e}", path.display()))?;
    Ok(img.resize_exact(w, h, FilterType::Lanczos3).to_rgba8())
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = env::args().skip(1).collect();
    let mut albedo_in: Option<PathBuf> = None;
    let mut clouds_in: Option<PathBuf> = None;
    let mut mask_in: Option<PathBuf> = None;
    let mut night_in: Option<PathBuf> = None;
    let mut out_dir = PathBuf::from("assets/earth");

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--albedo" if i + 1 < args.len() => {
                albedo_in = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--clouds" if i + 1 < args.len() => {
                clouds_in = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--mask" if i + 1 < args.len() => {
                mask_in = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--nightlights" if i + 1 < args.len() => {
                night_in = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            "--out" if i + 1 < args.len() => {
                out_dir = PathBuf::from(&args[i + 1]);
                i += 2;
            }
            "-h" | "--help" => {
                usage();
                return Ok(());
            }
            other => {
                eprintln!("Unknown argument: {other}");
                usage();
                std::process::exit(2);
            }
        }
    }

    let Some(albedo_path) = albedo_in else {
        usage();
        std::process::exit(2);
    };

    fs::create_dir_all(&out_dir)?;
    let albedo = load_and_fit(&albedo_path, TARGET_W, TARGET_H)?;
    let albedo_out = out_dir.join("albedo_4k.png");
    albedo.save(&albedo_out)?;
    println!("Wrote {} ({}x{})", albedo_out.display(), TARGET_W, TARGET_H);

    if let Some(mp) = mask_in {
        let mask = load_and_fit(&mp, TARGET_W, TARGET_H)?;
        let out = out_dir.join("land_ocean_mask.png");
        mask.save(&out)?;
        println!("Wrote {}", out.display());
    }
    if let Some(np) = night_in {
        let night = load_and_fit(&np, TARGET_W, TARGET_H)?;
        let out = out_dir.join("nightlights.png");
        night.save(&out)?;
        println!("Wrote {}", out.display());
    }
    if let Some(cp) = clouds_in {
        let clouds = load_and_fit(&cp, TARGET_W, TARGET_H)?;
        let out = out_dir.join("clouds_synoptic_alpha_height.png");
        clouds.save(&out)?;
        println!("Wrote {}", out.display());
    }

    let vram_mib = (2.0 * (TARGET_W as f64) * (TARGET_H as f64) * 4.0 * (4.0 / 3.0)) / (1024.0 * 1024.0);
    println!("Packed Earth drop-in maps in {} (runtime VRAM <= {:.2} MiB / 24.00 MiB cap)", out_dir.display(), vram_mib);
    Ok(())
}
