//! Phase 14b Stage 5: Offline `earth_tiles.pak` Builder (`NVPK` v1 zstd container).
//!
//! Reuses `render::pak` (`DeltaR16Planar2DZstd` `264×264` height tiles + `AlbedoBc1` metadata)
//! to package:
//! - Global coarse Earth elevation pyramid (`L0`, 6 cube faces, WGS84 quantized `[-11 km, +9 km]`)
//! - 3 Regional high-res `264×264` terrain patches:
//!     * Face 10: Cape Canaveral / KSC `LC-39A` (`28.608° N, -80.604° E`)
//!     * Face 11: Pacific splashdown ocean (`13.3° N, -169.1° E`)
//!     * Face 12: Rocky Mountains continental peak (`39.6° N, -106.0° E`)
//!
//! When `earth_tiles.pak` is absent in `--offline` tests, `sim::earth_env::AnalyticEarthTerrain`
//! provides a deterministic zero-alloc fallback.

use std::env;
use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::PathBuf;

use render::pak::{
    encode_height_r16_delta, PakIndexEntry, TileCodec, TileKey, TileKind, HEIGHT_TILE_DIM,
    PAK_HEADER_BYTES, PAK_MAGIC, PAK_VERSION,
};
use sim::earth_env::{AnalyticEarthTerrain, EarthTerrainProvider};

const ELEV_MIN_M: f64 = -11_000.0;
const ELEV_MAX_M: f64 = 9_000.0;

#[inline]
fn quantize_elev_m(h_m: f64) -> u16 {
    let t = ((h_m - ELEV_MIN_M) / (ELEV_MAX_M - ELEV_MIN_M)).clamp(0.0, 1.0);
    (t * 65_535.0).round() as u16
}

fn cube_face_to_dir(face: u8, u: f64, v: f64) -> [f64; 3] {
    let s = u * 2.0 - 1.0;
    let t = v * 2.0 - 1.0;
    let raw = match face {
        0 => [1.0, -t, -s],
        1 => [-1.0, -t, s],
        2 => [s, 1.0, t],
        3 => [s, -1.0, -t],
        4 => [s, -t, 1.0],
        _ => [-s, -t, -1.0],
    };
    let n = (raw[0] * raw[0] + raw[1] * raw[1] + raw[2] * raw[2]).sqrt().max(1e-12);
    [raw[0] / n, raw[1] / n, raw[2] / n]
}

fn build_global_face_tile(terrain: &AnalyticEarthTerrain, face: u8) -> Vec<u16> {
    let mut tile = Vec::with_capacity(HEIGHT_TILE_DIM * HEIGHT_TILE_DIM);
    for j in 0..HEIGHT_TILE_DIM {
        let v = j as f64 / (HEIGHT_TILE_DIM - 1) as f64;
        for i in 0..HEIGHT_TILE_DIM {
            let u = i as f64 / (HEIGHT_TILE_DIM - 1) as f64;
            let d = cube_face_to_dir(face, u, v);
            let lat = d[2].clamp(-1.0, 1.0).asin();
            let lon = d[1].atan2(d[0]);
            tile.push(quantize_elev_m(terrain.height_m(lat, lon)));
        }
    }
    tile
}

fn build_regional_patch_tile(
    terrain: &AnalyticEarthTerrain,
    center_lat_deg: f64,
    center_lon_deg: f64,
    half_span_deg: f64,
    micro_amp_m: f64,
) -> Vec<u16> {
    let mut tile = Vec::with_capacity(HEIGHT_TILE_DIM * HEIGHT_TILE_DIM);
    for j in 0..HEIGHT_TILE_DIM {
        let tv = (j as f64 / (HEIGHT_TILE_DIM - 1) as f64) * 2.0 - 1.0;
        let lat_d = center_lat_deg + tv * half_span_deg;
        for i in 0..HEIGHT_TILE_DIM {
            let tu = (i as f64 / (HEIGHT_TILE_DIM - 1) as f64) * 2.0 - 1.0;
            let lon_d = center_lon_deg + tu * half_span_deg;
            let base = terrain.height_m(lat_d.to_radians(), lon_d.to_radians());
            let detail = micro_amp_m
                * ((tu * 19.0).sin() * (tv * 23.0).cos()
                    + 0.45 * (tu * 47.0 + 0.8).cos() * (tv * 53.0).sin());
            tile.push(quantize_elev_m(base + detail));
        }
    }
    tile
}

fn main() {
    let args: Vec<String> = env::args().collect();
    let mut out_path = PathBuf::from("assets/paks/earth_tiles.pak");
    let mut i = 1;
    while i < args.len() {
        if args[i] == "--out" {
            if let Some(p) = args.get(i + 1) {
                out_path = PathBuf::from(p);
            }
            i += 1;
        }
        i += 1;
    }

    if let Some(parent) = out_path.parent() {
        fs::create_dir_all(parent).expect("create earth_tiles.pak parent dir");
    }

    let terrain = AnalyticEarthTerrain;
    let mut entries_raw: Vec<(TileKey, Vec<u8>, u32, TileCodec)> = Vec::new();

    // Global L0 cube pyramid (6 faces)
    for face in 0u8..6u8 {
        let samples = build_global_face_tile(&terrain, face);
        let mut raw_le = Vec::with_capacity(samples.len() * 2);
        for s in &samples { raw_le.extend_from_slice(&s.to_le_bytes()); }
        let raw_len = raw_le.len() as u32;
        let planar = encode_height_r16_delta(&raw_le, HEIGHT_TILE_DIM);
        let comp = zstd::bulk::compress(&planar, 6).expect("zstd compress global tile");
        entries_raw.push((
            TileKey::new(TileKind::HeightR16, 0, face, 0, 0),
            comp,
            raw_len,
            TileCodec::DeltaR16Planar2DZstd,
        ));
    }

    // 3 Regional 264x264 high-res terrain patches (face IDs 10, 11, 12 at level 6)
    let regions = [
        (10u8, "ksc_lc39a", 28.608, -80.604, 0.25, 1.8),
        (11u8, "pacific_splashdown", 13.3, -169.1, 1.50, 12.0),
        (12u8, "rocky_mountains", 39.6, -106.0, 0.50, 185.0),
    ];
    for (face, name, lat_d, lon_d, span_d, amp_m) in regions {
        let samples = build_regional_patch_tile(&terrain, lat_d, lon_d, span_d, amp_m);
        let mut raw_le = Vec::with_capacity(samples.len() * 2);
        for s in &samples { raw_le.extend_from_slice(&s.to_le_bytes()); }
        let raw_len = raw_le.len() as u32;
        let planar = encode_height_r16_delta(&raw_le, HEIGHT_TILE_DIM);
        let comp = zstd::bulk::compress(&planar, 6).expect("zstd compress regional patch");
        println!(
            "[patch] {name:20} face={face} center=({lat_d:.3}°, {lon_d:.3}°) raw={raw_len}B comp={}B",
            comp.len()
        );
        entries_raw.push((
            TileKey::new(TileKind::HeightR16, 6, face, 0, 0),
            comp,
            raw_len,
            TileCodec::DeltaR16Planar2DZstd,
        ));
    }

    // Sort by TileKey for O(log N) binary search in NVPK reader
    entries_raw.sort_by_key(|(k, _, _, _)| *k);

    let file = File::create(&out_path).expect("create earth_tiles.pak");
    let mut w = BufWriter::new(file);
    w.write_all(&[0u8; PAK_HEADER_BYTES]).expect("write header placeholder");

    let mut offset = PAK_HEADER_BYTES as u64;
    let mut index: Vec<PakIndexEntry> = Vec::with_capacity(entries_raw.len());
    for (key, comp, raw_len, codec) in &entries_raw {
        w.write_all(comp).expect("write tile payload");
        index.push(PakIndexEntry {
            key: *key,
            offset,
            compressed_len: comp.len() as u32,
            raw_len: *raw_len,
            codec: *codec as u32,
        });
        offset += comp.len() as u64;
    }

    let index_offset = offset;
    for e in &index {
        w.write_all(&e.key.0.to_le_bytes()).unwrap();
        w.write_all(&e.offset.to_le_bytes()).unwrap();
        w.write_all(&e.compressed_len.to_le_bytes()).unwrap();
        w.write_all(&e.raw_len.to_le_bytes()).unwrap();
        w.write_all(&e.codec.to_le_bytes()).unwrap();
    }
    w.flush().unwrap();
    drop(w);

    // Patch header at offset 0
    use std::io::{Seek, SeekFrom};
    let mut f = fs::OpenOptions::new().write(true).open(&out_path).unwrap();
    f.seek(SeekFrom::Start(0)).unwrap();
    f.write_all(&PAK_MAGIC).unwrap();
    f.write_all(&PAK_VERSION.to_le_bytes()).unwrap();
    f.write_all(&(index.len() as u64).to_le_bytes()).unwrap();
    f.write_all(&index_offset.to_le_bytes()).unwrap();
    f.write_all(&0u64.to_le_bytes()).unwrap();

    let total_bytes = fs::metadata(&out_path).unwrap().len();
    println!(
        "[done] Wrote {} ({} tiles, {} bytes, NVPK v{})",
        out_path.display(),
        index.len(),
        total_bytes,
        PAK_VERSION
    );
}
