//! Reproducible CLI packer for optional 0.5–2 m/px LROC NAC regional DEM + orthoimagery
//! patches (`assets/paks/nac/<site_id>.pak`, `LNAC` v1 format).
//!
//! Ingests official NASA PDS LROC NAC DTM + orthoimagery cutouts (converted from PDS
//! GeoTIFF/ISIS to 16-bit PNG height + 8-bit PNG ortho) and writes a zstd-compressed
//! regional `.pak` with embedded `NacPatchManifest` license & PDS product attribution.
//!
//! Usage:
//!   cargo run -p assets-tooling --bin pack_lroc_nac -- \
//!     --site reiner_gamma --dtm dtm_16bit.png --ortho ortho_8bit.png \
//!     --elev-min -1250.0 --elev-max -1180.0 --radius-m 2048.0 \
//!     --pds M119707452LE,M119707452RE --out assets/paks/nac/reiner_gamma.pak

use std::env;
use std::path::PathBuf;

use render::nac_patch::{write_nac_pak, CURATED_NAC_SITES, NacPatchManifest};

fn usage() {
    eprintln!("Usage: pack_lroc_nac --site <reiner_gamma|nobile_rim|malapert_massif|shackleton_rim> --dtm <16bit_png> --ortho <8bit_png> --elev-min <m> --elev-max <m> [--radius-m 2048] [--feather 0.35] [--pds ID1,ID2] [--out assets/paks/nac/<site>.pak]");
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = env::args().skip(1).collect();
    let mut site_id = String::new();
    let mut dtm_path: Option<PathBuf> = None;
    let mut ortho_path: Option<PathBuf> = None;
    let mut elev_min = -1500.0_f32;
    let mut elev_max = -1200.0_f32;
    let mut radius_m = 2048.0_f64;
    let mut feather = 0.35_f64;
    let mut pds_ids: Vec<String> = Vec::new();
    let mut out_path: Option<PathBuf> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--site" if i + 1 < args.len() => { site_id = args[i + 1].clone(); i += 2; }
            "--dtm" if i + 1 < args.len() => { dtm_path = Some(PathBuf::from(&args[i + 1])); i += 2; }
            "--ortho" if i + 1 < args.len() => { ortho_path = Some(PathBuf::from(&args[i + 1])); i += 2; }
            "--elev-min" if i + 1 < args.len() => { elev_min = args[i + 1].parse()?; i += 2; }
            "--elev-max" if i + 1 < args.len() => { elev_max = args[i + 1].parse()?; i += 2; }
            "--radius-m" if i + 1 < args.len() => { radius_m = args[i + 1].parse()?; i += 2; }
            "--feather" if i + 1 < args.len() => { feather = args[i + 1].parse()?; i += 2; }
            "--pds" if i + 1 < args.len() => {
                pds_ids = args[i + 1].split(',').map(|s| s.trim().to_owned()).filter(|s| !s.is_empty()).collect();
                i += 2;
            }
            "--out" if i + 1 < args.len() => { out_path = Some(PathBuf::from(&args[i + 1])); i += 2; }
            "-h" | "--help" => { usage(); return Ok(()); }
            other => { eprintln!("Unknown argument: {other}"); usage(); std::process::exit(2); }
        }
    }

    let Some(site) = CURATED_NAC_SITES.iter().find(|s| s.site_id == site_id) else {
        eprintln!("Unknown or missing --site '{site_id}'. Curated sites: reiner_gamma, nobile_rim, malapert_massif, shackleton_rim");
        usage();
        std::process::exit(2);
    };
    let (Some(dp), Some(op)) = (dtm_path, ortho_path) else {
        usage();
        std::process::exit(2);
    };

    let dtm_img = image::open(&dp)?.to_luma16();
    let (dw, dh) = dtm_img.dimensions();
    let span = (elev_max - elev_min).max(1e-3);
    let dtm_m: Vec<f32> = dtm_img
        .as_raw()
        .iter()
        .map(|&v| elev_min + (v as f32 / 65535.0) * span)
        .collect();

    let ortho_img = image::open(&op)?.to_luma8();
    let (ow, oh) = ortho_img.dimensions();
    let ortho_u8 = ortho_img.into_raw();

    let manifest = NacPatchManifest {
        site_id: site.site_id.to_owned(),
        display_name: site.display_name.to_owned(),
        center_lat_deg: site.center_lat_deg,
        center_lon_east_deg: site.center_lon_east_deg,
        radius_m,
        feather_fraction: feather.clamp(0.10, 0.50),
        dtm_resolution_m: site.nominal_dtm_m_per_px,
        ortho_resolution_m: site.nominal_ortho_m_per_px,
        elevation_min_m: elev_min,
        elevation_max_m: elev_max,
        pds_product_ids: if pds_ids.is_empty() {
            vec!["LROC_NAC_PDS_CUTOUT".to_owned()]
        } else {
            pds_ids
        },
        credit: "NASA/GSFC/Arizona State University — Lunar Reconnaissance Orbiter Camera (LROC NAC)".to_owned(),
        license: "Public Domain (NASA PDS)".to_owned(),
    };

    let out = out_path.unwrap_or_else(|| PathBuf::from(format!("assets/paks/nac/{}.pak", site.site_id)));
    let bytes = write_nac_pak(&out, &manifest, dw, dh, &dtm_m, ow, oh, &ortho_u8)?;
    println!(
        "Packed LROC NAC regional patch {} ({} bytes; DTM {}x{}, Ortho {}x{}, feather={:.2})",
        out.display(),
        bytes,
        dw,
        dh,
        ow,
        oh,
        manifest.feather_fraction
    );
    Ok(())
}
