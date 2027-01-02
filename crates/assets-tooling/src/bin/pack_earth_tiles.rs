//! Phase 14b.1b: Offline Real-Data `earth_tiles.pak` Builder (`NVPK` v1 zstd container).
//!
//! Ingests REAL public-domain Earth datasets from `--upstream-dir`
//! (default `docs/refs/earth/upstream/earth_real/`):
//!   - `ETOPO_2022_v1_60s_N90W180_surface.tif` (NOAA 1-arcmin 21600x10800 float32 GeoTIFF)
//!   - `N28W081.hgt.gz` (1-arcsec USGS/Mapzen SRTM KSC / Cape Canaveral + bathymetry)
//!   - `N39W106.hgt.gz` + `N39W107.hgt.gz` (1-arcsec SRTM Rocky Mountains)
//!   - `BlackMarble_2016_3km.jpg` (NASA Black Marble 2016 VIIRS DNB)
//!   - `world.topo.bathy.200401.3x21600x10800.jpg` (NASA BMNG Jan 2004 Topo+Bathy)
//!
//! Packs (every entry strictly `< 16 MiB` raw payload):
//!   1. Global ETOPO 2022 cube pyramid `L0..=L3`, faces `0..6` (`510` HeightR16 264x264 tiles)
//!   2. Regional KSC `face=10` `L6..=L9` (`85` tiles, real `N28W081.hgt` + ETOPO voids)
//!   3. Regional Pacific `face=11` `L6..=L8` (`21` tiles, real ETOPO 2022 bathymetry)
//!   4. Regional Rockies `face=12` `L6..=L9` (`85` tiles, stitched `N39W106`+`N39W107`)
//!   5. Global `8192x4096` BC4 Black Marble nightlights `face=20` (mip 0 as 4x 8192x1024 strips, mips 1..=13)
//!   6. Global `8192x4096` BC4 sharp ETOPO land/water mask `face=21` (same 17-entry strip+mip layout)
//!   7. Regional `1024x1024` BC7 sRGB albedo (`EBCK` mipchain) for KSC `(0,22,0,0)` & Rockies `(0,23,0,0)`
//!   8. Regional `1024x1024` R8 SRTM water/land mask for KSC `(1,22,0,0)` (`0`=land, `160`=lagoon, `255`=Atlantic)
//!
//! Errors out if real inputs are missing unless `--synthetic-fallback` is explicitly passed.

use std::collections::VecDeque;
use std::env;
use std::fs::{self, File};
use std::io::{BufWriter, Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};

use flate2::read::GzDecoder;
use image::imageops::FilterType;
use image::ImageReader;
use render::earth_volumetrics::{
    quantize_earth_elev_m, EARTH_GLOBAL_CUBE_MAX_LEVEL, EARTH_KSC_ALBEDO_FACE,
    EARTH_KSC_CENTER_LAT_DEG, EARTH_KSC_CENTER_LON_DEG, EARTH_KSC_FACE, EARTH_KSC_HALF_SPAN_DEG,
    EARTH_KSC_MAX_LEVEL, EARTH_KSC_MIN_LEVEL, EARTH_LANDMASK_FACE, EARTH_NIGHTLIGHTS_FACE,
    EARTH_PACIFIC_CENTER_LAT_DEG, EARTH_PACIFIC_CENTER_LON_DEG, EARTH_PACIFIC_FACE,
    EARTH_PACIFIC_HALF_SPAN_DEG, EARTH_PACIFIC_MAX_LEVEL, EARTH_PACIFIC_MIN_LEVEL,
    EARTH_ROCKIES_ALBEDO_FACE, EARTH_ROCKIES_CENTER_LAT_DEG, EARTH_ROCKIES_CENTER_LON_DEG,
    EARTH_ROCKIES_FACE, EARTH_ROCKIES_HALF_SPAN_DEG, EARTH_ROCKIES_MAX_LEVEL,
    EARTH_ROCKIES_MIN_LEVEL,
};
use render::pak::{
    encode_height_r16_delta, PakIndexEntry, TileCodec, TileKey, TileKind, HEIGHT_TILE_DIM,
    MAX_TILE_RAW_BYTES, PAK_HEADER_BYTES, PAK_MAGIC, PAK_VERSION,
};
use sim::earth_env::{AnalyticEarthTerrain, EarthTerrainProvider};

// ---------------------------------------------------------------------------
// Real Dataset Loaders (ETOPO 2022 GeoTIFF, SRTM .hgt.gz)
// ---------------------------------------------------------------------------

struct GlobalDem {
    w: usize,
    h: usize,
    elev_m: Vec<f32>,
}

impl GlobalDem {
    #[inline]
    fn sample(&self, lat_deg: f64, lon_deg: f64) -> f64 {
        let u = ((lon_deg + 180.0) / 360.0).rem_euclid(1.0);
        let v = ((90.0 - lat_deg) / 180.0).clamp(0.0, 1.0);
        let fx = u * self.w as f64 - 0.5;
        let fy = v * self.h as f64 - 0.5;
        let x0 = fx.floor() as isize;
        let y0 = fy.floor() as isize;
        let tx = (fx - x0 as f64) as f32;
        let ty = (fy - y0 as f64) as f32;
        let wi = self.w as isize;
        let hi = self.h as isize;
        let sx0 = x0.rem_euclid(wi) as usize;
        let sx1 = (x0 + 1).rem_euclid(wi) as usize;
        let sy0 = y0.clamp(0, hi - 1) as usize;
        let sy1 = (y0 + 1).clamp(0, hi - 1) as usize;
        let h00 = self.elev_m[sy0 * self.w + sx0];
        let h10 = self.elev_m[sy0 * self.w + sx1];
        let h01 = self.elev_m[sy1 * self.w + sx0];
        let h11 = self.elev_m[sy1 * self.w + sx1];
        let a = h00 + (h10 - h00) * tx;
        let b = h01 + (h11 - h01) * tx;
        (a + (b - a) * ty) as f64
    }
}

fn decode_etopo_via_tiff_crate(path: &Path) -> Result<GlobalDem, String> {
    let f = File::open(path).map_err(|e| format!("open {}: {e}", path.display()))?;
    let mut dec = tiff::decoder::Decoder::new(f)
        .map_err(|e| format!("tiff init: {e}"))?
        .with_limits(tiff::decoder::Limits::unlimited());
    let (w, h) = dec.dimensions().map_err(|e| format!("tiff dims: {e}"))?;
    let res = dec.read_image().map_err(|e| format!("tiff read_image: {e}"))?;
    let elev_m = match res {
        tiff::decoder::DecodingResult::F32(v) => v,
        tiff::decoder::DecodingResult::F64(v) => v.into_iter().map(|x| x as f32).collect(),
        tiff::decoder::DecodingResult::I16(v) => v.into_iter().map(|x| x as f32).collect(),
        other => return Err(format!("unsupported ETOPO sample format: {:?}", std::mem::discriminant(&other))),
    };
    Ok(GlobalDem {
        w: w as usize,
        h: h as usize,
        elev_m,
    })
}

/// Clean fallback reader for tiled Deflate (`Compression=8`) IEEE-f32 (`Predictor=3`) GeoTIFFs.
fn decode_etopo_tiled_deflate_f32(path: &Path) -> Result<GlobalDem, String> {
    let mut f = File::open(path).map_err(|e| format!("open {}: {e}", path.display()))?;
    let mut hdr = [0u8; 8];
    f.read_exact(&mut hdr).map_err(|e| format!("read hdr: {e}"))?;
    let le = match &hdr[0..2] {
        b"II" => true,
        b"MM" => false,
        _ => return Err("not a TIFF".into()),
    };
    let r16 = |b: &[u8]| if le { u16::from_le_bytes([b[0], b[1]]) } else { u16::from_be_bytes([b[0], b[1]]) };
    let r32 = |b: &[u8]| if le { u32::from_le_bytes([b[0], b[1], b[2], b[3]]) } else { u32::from_be_bytes([b[0], b[1], b[2], b[3]]) };
    let r64 = |b: &[u8]| {
        if le {
            u64::from_le_bytes(b[0..8].try_into().unwrap())
        } else {
            u64::from_be_bytes(b[0..8].try_into().unwrap())
        }
    };
    let magic = r16(&hdr[2..4]);
    if magic != 42 {
        return Err(format!("unsupported TIFF magic {magic}"));
    }
    let ifd_off = r32(&hdr[4..8]) as u64;
    f.seek(SeekFrom::Start(ifd_off)).map_err(|e| e.to_string())?;
    let mut cnt_b = [0u8; 2];
    f.read_exact(&mut cnt_b).map_err(|e| e.to_string())?;
    let n_tags = r16(&cnt_b) as usize;

    let mut width = 0usize;
    let mut height = 0usize;
    let mut tile_w = 0usize;
    let mut tile_h = 0usize;
    let mut predictor = 1u16;
    let mut compression = 1u16;
    let mut tile_offs: Option<(u16, usize, u64)> = None;
    let mut tile_cnts: Option<(u16, usize, u64)> = None;

    for _ in 0..n_tags {
        let mut ent = [0u8; 12];
        f.read_exact(&mut ent).map_err(|e| e.to_string())?;
        let tag = r16(&ent[0..2]);
        let typ = r16(&ent[2..4]);
        let cnt = r32(&ent[4..8]) as usize;
        let val_u32 = r32(&ent[8..12]);
        let val_scalar = if typ == 3 && cnt == 1 { r16(&ent[8..10]) as usize } else { val_u32 as usize };
        match tag {
            256 => width = val_scalar,
            257 => height = val_scalar,
            259 => compression = val_scalar as u16,
            317 => predictor = val_scalar as u16,
            322 => tile_w = val_scalar,
            323 => tile_h = val_scalar,
            324 => tile_offs = Some((typ, cnt, val_u32 as u64)),
            325 => tile_cnts = Some((typ, cnt, val_u32 as u64)),
            _ => {}
        }
    }
    if compression != 8 || tile_w == 0 || tile_h == 0 || (predictor != 1 && predictor != 3) {
        return Err(format!(
            "fallback cannot read comp={compression} pred={predictor} tw={tile_w} th={tile_h}"
        ));
    }
    let read_u64_array = |f: &mut File, spec: (u16, usize, u64)| -> Result<Vec<u64>, String> {
        let (typ, cnt, off) = spec;
        let elem_sz = match typ { 3 => 2, 4 => 4, 16 => 8, _ => return Err(format!("bad tag type {typ}")) };
        let mut raw = vec![0u8; cnt * elem_sz];
        f.seek(SeekFrom::Start(off)).map_err(|e| e.to_string())?;
        f.read_exact(&mut raw).map_err(|e| e.to_string())?;
        let mut out = Vec::with_capacity(cnt);
        for i in 0..cnt {
            let s = &raw[i * elem_sz..(i + 1) * elem_sz];
            out.push(match elem_sz {
                2 => r16(s) as u64,
                4 => r32(s) as u64,
                _ => r64(s),
            });
        }
        Ok(out)
    };
    let offs = read_u64_array(&mut f, tile_offs.ok_or("missing TileOffsets")?)?;
    let cnts = read_u64_array(&mut f, tile_cnts.ok_or("missing TileByteCounts")?)?;
    let tiles_x = (width + tile_w - 1) / tile_w;
    let tiles_y = (height + tile_h - 1) / tile_h;
    let mut elev_m = vec![0.0_f32; width * height];
    let mut comp_buf = Vec::new();
    let row_bytes = tile_w * 4;
    let mut dec_buf = vec![0u8; row_bytes * tile_h];
    let mut unpred_row = vec![0u8; row_bytes];

    for ty in 0..tiles_y {
        for tx in 0..tiles_x {
            let tidx = ty * tiles_x + tx;
            let clen = cnts[tidx] as usize;
            comp_buf.resize(clen, 0);
            f.seek(SeekFrom::Start(offs[tidx])).map_err(|e| e.to_string())?;
            f.read_exact(&mut comp_buf).map_err(|e| e.to_string())?;
            dec_buf.clear();
            let mut z = flate2::read::ZlibDecoder::new(comp_buf.as_slice());
            z.read_to_end(&mut dec_buf).map_err(|e| format!("tile {tidx} zlib: {e}"))?;
            if dec_buf.len() < row_bytes * tile_h {
                return Err(format!("tile {tidx} short decode {}", dec_buf.len()));
            }
            for ry in 0..tile_h {
                let gy = ty * tile_h + ry;
                if gy >= height {
                    break;
                }
                let src = &dec_buf[ry * row_bytes..(ry + 1) * row_bytes];
                if predictor == 3 {
                    // Undo TIFF horizontal byte differencing, then de-interleave big-endian float byte planes.
                    unpred_row.copy_from_slice(src);
                    for k in 1..row_bytes {
                        unpred_row[k] = unpred_row[k].wrapping_add(unpred_row[k - 1]);
                    }
                    let row_out = &mut elev_m[gy * width..gy * width + width];
                    for rx in 0..tile_w {
                        let gx = tx * tile_w + rx;
                        if gx >= width {
                            break;
                        }
                        let b = [
                            unpred_row[rx],
                            unpred_row[tile_w + rx],
                            unpred_row[tile_w * 2 + rx],
                            unpred_row[tile_w * 3 + rx],
                        ];
                        row_out[gx] = f32::from_be_bytes(b);
                    }
                } else {
                    let row_out = &mut elev_m[gy * width..gy * width + width];
                    for rx in 0..tile_w {
                        let gx = tx * tile_w + rx;
                        if gx >= width {
                            break;
                        }
                        let o = rx * 4;
                        let v = if le {
                            f32::from_le_bytes([src[o], src[o + 1], src[o + 2], src[o + 3]])
                        } else {
                            f32::from_be_bytes([src[o], src[o + 1], src[o + 2], src[o + 3]])
                        };
                        row_out[gx] = v;
                    }
                }
            }
        }
    }
    Ok(GlobalDem {
        w: width,
        h: height,
        elev_m,
    })
}

fn load_etopo_2022(path: &Path) -> Result<GlobalDem, String> {
    match decode_etopo_via_tiff_crate(path) {
        Ok(d) => {
            println!("[etopo] decoded {}x{} via tiff crate", d.w, d.h);
            Ok(d)
        }
        Err(e) => {
            eprintln!("[etopo] tiff crate returned ({e}); using tiled Deflate Predictor=3 fallback...");
            let d = decode_etopo_tiled_deflate_f32(path)?;
            println!("[etopo] decoded {}x{} via tiled Deflate f32 fallback", d.w, d.h);
            Ok(d)
        }
    }
}

struct SrtmTile {
    lat_sw_deg: i32,
    lon_sw_deg: i32,
    dim: usize,
    elev_m: Vec<f32>,
}

impl SrtmTile {
    fn load_hgt_gz(path: &Path, lat_sw_deg: i32, lon_sw_deg: i32, etopo: &GlobalDem) -> Result<Self, String> {
        let f = File::open(path).map_err(|e| format!("open {}: {e}", path.display()))?;
        let mut raw = Vec::with_capacity(3601 * 3601 * 2);
        GzDecoder::new(f)
            .read_to_end(&mut raw)
            .map_err(|e| format!("gunzip {}: {e}", path.display()))?;
        let samples = raw.len() / 2;
        let dim = (samples as f64).sqrt().round() as usize;
        if dim * dim * 2 != raw.len() {
            return Err(format!("unexpected HGT byte length {} in {}", raw.len(), path.display()));
        }
        let mut elev_m = Vec::with_capacity(samples);
        let mut voids = 0usize;
        for r in 0..dim {
            let lat_d = (lat_sw_deg + 1) as f64 - r as f64 / (dim - 1) as f64;
            for c in 0..dim {
                let off = (r * dim + c) * 2;
                let v = i16::from_be_bytes([raw[off], raw[off + 1]]);
                // AWS Skadi/SRTM marks voids as -32768 or positive overflow 32767 (seen in N28W081).
                if v == -32768 || v == 32767 {
                    let lon_d = lon_sw_deg as f64 + c as f64 / (dim - 1) as f64;
                    elev_m.push(etopo.sample(lat_d, lon_d) as f32);
                    voids += 1;
                } else {
                    elev_m.push(v as f32);
                }
            }
        }
        let (mut mn, mut mx) = (f32::INFINITY, f32::NEG_INFINITY);
        for &h in &elev_m {
            mn = mn.min(h);
            mx = mx.max(h);
        }
        println!(
            "[srtm] {} ({dim}x{dim}) min={mn:.1}m max={mx:.1}m voids_filled={voids}",
            path.file_name().unwrap().to_string_lossy()
        );
        Ok(Self {
            lat_sw_deg,
            lon_sw_deg,
            dim,
            elev_m,
        })
    }

    #[inline]
    fn contains(&self, lat_deg: f64, lon_deg: f64) -> bool {
        lat_deg >= self.lat_sw_deg as f64
            && lat_deg <= (self.lat_sw_deg + 1) as f64
            && lon_deg >= self.lon_sw_deg as f64
            && lon_deg <= (self.lon_sw_deg + 1) as f64
    }

    #[inline]
    fn sample(&self, lat_deg: f64, lon_deg: f64) -> f64 {
        let fy = (((self.lat_sw_deg + 1) as f64 - lat_deg) * (self.dim - 1) as f64)
            .clamp(0.0, (self.dim - 1) as f64);
        let fx = ((lon_deg - self.lon_sw_deg as f64) * (self.dim - 1) as f64)
            .clamp(0.0, (self.dim - 1) as f64);
        let x0 = fx.floor() as usize;
        let y0 = fy.floor() as usize;
        let x1 = (x0 + 1).min(self.dim - 1);
        let y1 = (y0 + 1).min(self.dim - 1);
        let tx = (fx - x0 as f64) as f32;
        let ty = (fy - y0 as f64) as f32;
        let h00 = self.elev_m[y0 * self.dim + x0];
        let h10 = self.elev_m[y0 * self.dim + x1];
        let h01 = self.elev_m[y1 * self.dim + x0];
        let h11 = self.elev_m[y1 * self.dim + x1];
        let a = h00 + (h10 - h00) * tx;
        let b = h01 + (h11 - h01) * tx;
        (a + (b - a) * ty) as f64
    }
}

// ---------------------------------------------------------------------------
// BC4 & BC7 Mode-6 Encoders (matching pack_earth_maps.rs EBCK format)
// ---------------------------------------------------------------------------

fn encode_bc4_level(gray: &[u8], w: u32, h: u32) -> Vec<u8> {
    let bw = (w.max(4) + 3) / 4;
    let bh = (h.max(4) + 3) / 4;
    let mut out = Vec::with_capacity((bw * bh * 8) as usize);
    for by in 0..bh {
        for bx in 0..bw {
            let mut vals = [0u8; 16];
            let mut vmin = 255u8;
            let mut vmax = 0u8;
            for py in 0..4 {
                let sy = (by * 4 + py).min(h - 1);
                for px in 0..4 {
                    let sx = (bx * 4 + px).min(w - 1);
                    let v = gray[(sy * w + sx) as usize];
                    vals[(py * 4 + px) as usize] = v;
                    vmin = vmin.min(v);
                    vmax = vmax.max(v);
                }
            }
            let e0 = vmax;
            let e1 = vmin;
            let span = (e0 as f32 - e1 as f32).max(1.0);
            let mut bits: u64 = 0;
            for (k, &v) in vals.iter().enumerate() {
                let t = ((v as f32 - e1 as f32) / span).clamp(0.0, 1.0);
                let idx: u64 = if t >= 13.0 / 14.0 {
                    0
                } else if t <= 1.0 / 14.0 {
                    1
                } else {
                    let step = ((1.0 - t) * 7.0).round().clamp(1.0, 6.0) as u64;
                    step + 1
                };
                bits |= (idx & 0x7) << (k * 3);
            }
            out.push(e0);
            out.push(e1);
            for b in 0..6 {
                out.push(((bits >> (b * 8)) & 0xFF) as u8);
            }
        }
    }
    out
}

fn encode_bc7_mode6_level(rgba: &[u8], w: u32, h: u32) -> Vec<u8> {
    let bw = (w.max(4) + 3) / 4;
    let bh = (h.max(4) + 3) / 4;
    let mut out = Vec::with_capacity((bw * bh * 16) as usize);
    for by in 0..bh {
        for bx in 0..bw {
            let mut px = [[0u8; 4]; 16];
            let mut min_c = [255u8; 4];
            let mut max_c = [0u8; 4];
            for y in 0..4 {
                let sy = (by * 4 + y).min(h - 1);
                for x in 0..4 {
                    let sx = (bx * 4 + x).min(w - 1);
                    let base = ((sy * w + sx) * 4) as usize;
                    let idx = (y * 4 + x) as usize;
                    for c in 0..4 {
                        let v = rgba[base + c];
                        px[idx][c] = v;
                        min_c[c] = min_c[c].min(v);
                        max_c[c] = max_c[c].max(v);
                    }
                }
            }
            let dir = [
                max_c[0] as f32 - min_c[0] as f32,
                max_c[1] as f32 - min_c[1] as f32,
                max_c[2] as f32 - min_c[2] as f32,
                max_c[3] as f32 - min_c[3] as f32,
            ];
            let len2 = dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2] + dir[3] * dir[3];
            let mut idxs = [0u8; 16];
            if len2 > 1e-3 {
                for k in 0..16 {
                    let dot = (px[k][0] as f32 - min_c[0] as f32) * dir[0]
                        + (px[k][1] as f32 - min_c[1] as f32) * dir[1]
                        + (px[k][2] as f32 - min_c[2] as f32) * dir[2]
                        + (px[k][3] as f32 - min_c[3] as f32) * dir[3];
                    let t = (dot / len2).clamp(0.0, 1.0);
                    idxs[k] = (t * 15.0).round().clamp(0.0, 15.0) as u8;
                }
            }
            let mut e0 = min_c;
            let mut e1 = max_c;
            if idxs[0] >= 8 {
                std::mem::swap(&mut e0, &mut e1);
                for v in &mut idxs {
                    *v = 15 - *v;
                }
            }
            let mut block: u128 = 1u128 << 6;
            let mut bit = 7u32;
            for c in 0..4 {
                block |= ((e0[c] >> 1) as u128) << bit;
                bit += 7;
                block |= ((e1[c] >> 1) as u128) << bit;
                bit += 7;
            }
            block |= ((e0[0] & 1) as u128) << bit;
            bit += 1;
            block |= ((e1[0] & 1) as u128) << bit;
            bit += 1;
            block |= ((idxs[0] & 0x7) as u128) << bit;
            bit += 3;
            for k in 1..16 {
                block |= ((idxs[k] & 0xF) as u128) << bit;
                bit += 4;
            }
            out.extend_from_slice(&block.to_le_bytes());
        }
    }
    out
}

fn build_ebck_bc7_bytes(w: u32, h: u32, rgba_top: Vec<u8>) -> Vec<u8> {
    let mip_count = (32 - w.max(h).leading_zeros()).min(14) as u16;
    let mut buf = Vec::new();
    buf.extend_from_slice(b"EBCK");
    buf.extend_from_slice(&w.to_le_bytes());
    buf.extend_from_slice(&h.to_le_bytes());
    buf.extend_from_slice(&7u16.to_le_bytes()); // Bc7RgbaUnormSrgb
    buf.extend_from_slice(&mip_count.to_le_bytes());

    let mut cur = rgba_top;
    let (mut lw, mut lh) = (w, h);
    for m in 0..mip_count {
        let enc = encode_bc7_mode6_level(&cur, lw, lh);
        buf.extend_from_slice(&(enc.len() as u32).to_le_bytes());
        buf.extend_from_slice(&enc);
        if m + 1 < mip_count {
            let nw = (lw / 2).max(1);
            let nh = (lh / 2).max(1);
            let mut next = vec![0u8; (nw * nh * 4) as usize];
            for y in 0..nh {
                for x in 0..nw {
                    for ch in 0..4 {
                        let mut sum = 0u32;
                        for dy in 0..2 {
                            for dx in 0..2 {
                                let sx = (x * 2 + dx).min(lw - 1);
                                let sy = (y * 2 + dy).min(lh - 1);
                                sum += cur[((sy * lw + sx) * 4 + ch) as usize] as u32;
                            }
                        }
                        next[((y * nw + x) * 4 + ch) as usize] = ((sum + 2) / 4) as u8;
                    }
                }
            }
            cur = next;
            lw = nw;
            lh = nh;
        }
    }
    buf
}

fn push_bc4_strip_pyramid(
    entries: &mut Vec<(TileKey, Vec<u8>, u32, TileCodec)>,
    face: u8,
    w: u32,
    h: u32,
    gray_top: Vec<u8>,
    zstd_level: i32,
) {
    assert_eq!(w, 8192);
    assert_eq!(h, 4096);
    // Split mip 0 into 4 horizontal 8192x1024 strips (4 MiB each, strictly < 16 MiB MAX_TILE_RAW_BYTES).
    let strips = 4u32;
    let strip_h = h / strips;
    for si in 0..strips {
        let y0 = (si * strip_h) as usize * w as usize;
        let y1 = y0 + strip_h as usize * w as usize;
        let raw_bc4 = encode_bc4_level(&gray_top[y0..y1], w, strip_h);
        assert!(raw_bc4.len() < MAX_TILE_RAW_BYTES);
        let comp = zstd::bulk::compress(&raw_bc4, zstd_level).expect("zstd bc4 strip");
        entries.push((
            TileKey::new(TileKind::AlbedoBc1, 0, face, si, 0),
            comp,
            raw_bc4.len() as u32,
            TileCodec::RawZstd,
        ));
    }

    let mip_count = (32 - w.max(h).leading_zeros()).min(14);
    let mut cur = gray_top;
    let (mut lw, mut lh) = (w, h);
    for m in 1..mip_count {
        let nw = (lw / 2).max(1);
        let nh = (lh / 2).max(1);
        let mut next = vec![0u8; (nw * nh) as usize];
        for y in 0..nh {
            for x in 0..nw {
                let mut sum = 0u32;
                for dy in 0..2 {
                    for dx in 0..2 {
                        let sx = (x * 2 + dx).min(lw - 1);
                        let sy = (y * 2 + dy).min(lh - 1);
                        sum += cur[(sy * lw + sx) as usize] as u32;
                    }
                }
                next[(y * nw + x) as usize] = ((sum + 2) / 4) as u8;
            }
        }
        cur = next;
        lw = nw;
        lh = nh;
        let raw_bc4 = encode_bc4_level(&cur, lw, lh);
        assert!(raw_bc4.len() < MAX_TILE_RAW_BYTES);
        let comp = zstd::bulk::compress(&raw_bc4, zstd_level).expect("zstd bc4 mip");
        entries.push((
            TileKey::new(TileKind::AlbedoBc1, m as u8, face, 0, 0),
            comp,
            raw_bc4.len() as u32,
            TileCodec::RawZstd,
        ));
    }
}

// ---------------------------------------------------------------------------
// Cube Face & Regional Heightfield Packing
// ---------------------------------------------------------------------------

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

fn push_height_tile(
    entries: &mut Vec<(TileKey, Vec<u8>, u32, TileCodec)>,
    level: u8,
    face: u8,
    ti: u32,
    tj: u32,
    samples: &[u16],
    zstd_level: i32,
) {
    let mut raw_le = Vec::with_capacity(samples.len() * 2);
    for &s in samples {
        raw_le.extend_from_slice(&s.to_le_bytes());
    }
    let raw_len = raw_le.len() as u32;
    let planar = encode_height_r16_delta(&raw_le, HEIGHT_TILE_DIM);
    let comp = zstd::bulk::compress(&planar, zstd_level).expect("zstd compress height tile");
    entries.push((
        TileKey::new(TileKind::HeightR16, level, face, ti, tj),
        comp,
        raw_len,
        TileCodec::DeltaR16Planar2DZstd,
    ));
}

fn build_ksc_water_mask_and_albedo(
    bmng_path: &Path,
    etopo: &GlobalDem,
    srtm_ksc: &SrtmTile,
) -> Result<(Vec<u8>, Vec<u8>), String> {
    let dim = 1024usize;
    let lat_min = EARTH_KSC_CENTER_LAT_DEG - EARTH_KSC_HALF_SPAN_DEG;
    let lat_max = EARTH_KSC_CENTER_LAT_DEG + EARTH_KSC_HALF_SPAN_DEG;
    let lon_min = EARTH_KSC_CENTER_LON_DEG - EARTH_KSC_HALF_SPAN_DEG;
    let lon_max = EARTH_KSC_CENTER_LON_DEG + EARTH_KSC_HALF_SPAN_DEG;

    let mut elev = vec![0.0_f32; dim * dim];
    let mut is_water = vec![false; dim * dim];
    for y in 0..dim {
        let lat_d = lat_max - (y as f64 + 0.5) / dim as f64 * (lat_max - lat_min);
        for x in 0..dim {
            let lon_d = lon_min + (x as f64 + 0.5) / dim as f64 * (lon_max - lon_min);
            let h = if srtm_ksc.contains(lat_d, lon_d) {
                srtm_ksc.sample(lat_d, lon_d)
            } else {
                etopo.sample(lat_d, lon_d)
            };
            elev[y * dim + x] = h as f32;
            is_water[y * dim + x] = h <= 0.45;
        }
    }

    // Flood-fill Atlantic open ocean from east border (0=land, 160=inland lagoon/river, 255=Atlantic).
    let mut mask = vec![0u8; dim * dim];
    let mut q = VecDeque::new();
    for y in 0..dim {
        let idx = y * dim + (dim - 1);
        if is_water[idx] {
            mask[idx] = 255;
            q.push_back((dim - 1, y));
        }
    }
    while let Some((x, y)) = q.pop_front() {
        for (nx, ny) in [
            (x.wrapping_sub(1), y),
            (x + 1, y),
            (x, y.wrapping_sub(1)),
            (x, y + 1),
        ] {
            if nx < dim && ny < dim {
                let ni = ny * dim + nx;
                if is_water[ni] && mask[ni] == 0 {
                    mask[ni] = 255;
                    q.push_back((nx, ny));
                }
            }
        }
    }
    let mut atl_px = 0usize;
    let mut lag_px = 0usize;
    let mut land_px = 0usize;
    for i in 0..dim * dim {
        if is_water[i] && mask[i] == 0 {
            mask[i] = 160;
            lag_px += 1;
        } else if mask[i] == 255 {
            atl_px += 1;
        } else {
            land_px += 1;
        }
    }
    println!(
        "[ksc-mask] 1024x1024 land={:.1}% lagoon={:.1}% atlantic={:.1}%",
        land_px as f64 * 100.0 / (dim * dim) as f64,
        lag_px as f64 * 100.0 / (dim * dim) as f64,
        atl_px as f64 * 100.0 / (dim * dim) as f64,
    );

    // Load BMNG Jan 2004 (21600x10800) once to crop KSC base colors and fuse with real SRTM water/elev.
    let mut reader = ImageReader::open(bmng_path).map_err(|e| format!("open BMNG: {e}"))?;
    reader.no_limits();
    let bmng = reader.decode().map_err(|e| format!("decode BMNG: {e}"))?.to_rgb8();
    let (bw, bh) = bmng.dimensions();

    let mut rgba = vec![255u8; dim * dim * 4];
    for y in 0..dim {
        let lat_d = lat_max - (y as f64 + 0.5) / dim as f64 * (lat_max - lat_min);
        let by = (((90.0 - lat_d) / 180.0) * bh as f64).clamp(0.0, (bh - 1) as f64) as u32;
        for x in 0..dim {
            let lon_d = lon_min + (x as f64 + 0.5) / dim as f64 * (lon_max - lon_min);
            let bx = (((lon_d + 180.0) / 360.0) * bw as f64).clamp(0.0, (bw - 1) as f64) as u32;
            let p = bmng.get_pixel(bx, by).0;
            let i = y * dim + x;
            let h = elev[i];
            let m = mask[i];

            let (mut r, mut g, mut b) = if m == 255 {
                // Deep Atlantic tapering cleanly toward coastal turquoise shelf.
                let shelf = (1.0 - (-h.min(0.0) / 30.0)).clamp(0.0, 1.0);
                (
                    12.0 + 34.0 * shelf,
                    38.0 + 82.0 * shelf,
                    82.0 + 56.0 * shelf,
                )
            } else if m == 160 {
                // Indian River / Banana River / Mosquito Lagoon brackish teal.
                (26.0, 74.0, 92.0)
            } else {
                // Fuse real BMNG satellite tone with Florida coastal elevation biome (dunes, scrub, pine flats).
                let br = p[0] as f32;
                let bg = p[1] as f32;
                let bb = p[2] as f32;
                let veg_t = ((h - 0.8) / 8.0).clamp(0.0, 1.0);
                let scrub_r = 46.0 + veg_t * 14.0;
                let scrub_g = 78.0 + veg_t * 16.0;
                let scrub_b = 44.0 + veg_t * 8.0;
                // Keep real satellite hue where land isn't blurred by coarse 500m BMNG ocean pixels.
                let bmng_is_ocean = bb > br + 8.0 && br < 40.0;
                let blend = if bmng_is_ocean { 0.88 } else { 0.45 };
                (
                    br * (1.0 - blend) + scrub_r * blend,
                    bg * (1.0 - blend) + scrub_g * blend,
                    bb * (1.0 - blend) + scrub_b * blend,
                )
            };

            // Subtle concrete pad landmark accents at real LC-39A (28.608389, -80.604333) & LC-39B (28.627222, -80.620833) & VAB (28.5861, -80.6514).
            if m == 0 {
                let d_a = ((lat_d - 28.608389) * 111.32).hypot((lon_d - (-80.604333)) * 97.7);
                let d_b = ((lat_d - 28.627222) * 111.32).hypot((lon_d - (-80.620833)) * 97.7);
                let d_v = ((lat_d - 28.5861) * 111.32).hypot((lon_d - (-80.6514)) * 97.7);
                let d_pad = d_a.min(d_b).min(d_v * 0.85);
                if d_pad < 0.45 {
                    let w = (1.0 - d_pad / 0.45).clamp(0.0, 1.0) as f32 * 0.85;
                    r = r * (1.0 - w) + 178.0 * w;
                    g = g * (1.0 - w) + 172.0 * w;
                    b = b * (1.0 - w) + 158.0 * w;
                }
            }

            let o = i * 4;
            rgba[o] = r.clamp(0.0, 255.0).round() as u8;
            rgba[o + 1] = g.clamp(0.0, 255.0).round() as u8;
            rgba[o + 2] = b.clamp(0.0, 255.0).round() as u8;
            rgba[o + 3] = 255;
        }
    }
    let ksc_ebck = build_ebck_bc7_bytes(dim as u32, dim as u32, rgba);
    Ok((mask, ksc_ebck))
}

fn build_rockies_albedo(
    bmng_path: &Path,
    srtm_106: &SrtmTile,
    srtm_107: &SrtmTile,
    etopo: &GlobalDem,
) -> Result<Vec<u8>, String> {
    let dim = 1024usize;
    let lat_min = EARTH_ROCKIES_CENTER_LAT_DEG - EARTH_ROCKIES_HALF_SPAN_DEG;
    let lat_max = EARTH_ROCKIES_CENTER_LAT_DEG + EARTH_ROCKIES_HALF_SPAN_DEG;
    let lon_min = EARTH_ROCKIES_CENTER_LON_DEG - EARTH_ROCKIES_HALF_SPAN_DEG;
    let lon_max = EARTH_ROCKIES_CENTER_LON_DEG + EARTH_ROCKIES_HALF_SPAN_DEG;

    let mut reader = ImageReader::open(bmng_path).map_err(|e| format!("open BMNG: {e}"))?;
    reader.no_limits();
    let bmng = reader.decode().map_err(|e| format!("decode BMNG: {e}"))?.to_rgb8();
    let (bw, bh) = bmng.dimensions();

    let mut rgba = vec![255u8; dim * dim * 4];
    for y in 0..dim {
        let lat_d = lat_max - (y as f64 + 0.5) / dim as f64 * (lat_max - lat_min);
        let by = (((90.0 - lat_d) / 180.0) * bh as f64).clamp(0.0, (bh - 1) as f64) as u32;
        for x in 0..dim {
            let lon_d = lon_min + (x as f64 + 0.5) / dim as f64 * (lon_max - lon_min);
            let bx = (((lon_d + 180.0) / 360.0) * bw as f64).clamp(0.0, (bw - 1) as f64) as u32;
            let p = bmng.get_pixel(bx, by).0;
            let h = if srtm_106.contains(lat_d, lon_d) {
                srtm_106.sample(lat_d, lon_d)
            } else if srtm_107.contains(lat_d, lon_d) {
                srtm_107.sample(lat_d, lon_d)
            } else {
                etopo.sample(lat_d, lon_d)
            } as f32;
            // Blend real BMNG color with alpine elevation treeline/granite/snow cues.
            let rock_t = ((h - 3250.0) / 450.0).clamp(0.0, 1.0);
            let snow_t = ((h - 3650.0) / 420.0).clamp(0.0, 1.0);
            let mut r = p[0] as f32 * (1.0 - rock_t * 0.45) + 128.0 * rock_t * 0.45;
            let mut g = p[1] as f32 * (1.0 - rock_t * 0.45) + 122.0 * rock_t * 0.45;
            let mut b = p[2] as f32 * (1.0 - rock_t * 0.45) + 114.0 * rock_t * 0.45;
            r = r * (1.0 - snow_t * 0.72) + 225.0 * snow_t * 0.72;
            g = g * (1.0 - snow_t * 0.72) + 230.0 * snow_t * 0.72;
            b = b * (1.0 - snow_t * 0.72) + 238.0 * snow_t * 0.72;
            let o = (y * dim + x) * 4;
            rgba[o] = r.clamp(0.0, 255.0).round() as u8;
            rgba[o + 1] = g.clamp(0.0, 255.0).round() as u8;
            rgba[o + 2] = b.clamp(0.0, 255.0).round() as u8;
            rgba[o + 3] = 255;
        }
    }
    Ok(build_ebck_bc7_bytes(dim as u32, dim as u32, rgba))
}

fn build_global_land_mask_8k(etopo: &GlobalDem) -> Vec<u8> {
    let tw = 8192usize;
    let th = 4096usize;
    let mut out = vec![0u8; tw * th];
    let mut land_cnt = 0u64;
    for y in 0..th {
        let y0 = y * etopo.h / th;
        let y1 = ((y + 1) * etopo.h / th).max(y0 + 1).min(etopo.h);
        for x in 0..tw {
            let x0 = x * etopo.w / tw;
            let x1 = ((x + 1) * etopo.w / tw).max(x0 + 1).min(etopo.w);
            let mut land = 0u32;
            let mut tot = 0u32;
            for sy in y0..y1 {
                let row = sy * etopo.w;
                for sx in x0..x1 {
                    if etopo.elev_m[row + sx] > 0.0 {
                        land += 1;
                    }
                    tot += 1;
                }
            }
            let frac = land as f32 / tot.max(1) as f32;
            let v = (frac * 255.0).round() as u8;
            out[y * tw + x] = v;
            if v >= 128 {
                land_cnt += 1;
            }
        }
    }
    println!(
        "[landmask-8k] ETOPO 2022 global land={:.2}% ocean={:.2}%",
        land_cnt as f64 * 100.0 / (tw * th) as f64,
        100.0 - land_cnt as f64 * 100.0 / (tw * th) as f64
    );
    out
}

fn build_nightlights_8k_masked(black_marble_path: &Path, land_mask_8k: &[u8]) -> Result<Vec<u8>, String> {
    let mut reader = ImageReader::open(black_marble_path)
        .map_err(|e| format!("open Black Marble: {e}"))?;
    reader.no_limits();
    let img = reader
        .decode()
        .map_err(|e| format!("decode Black Marble: {e}"))?;
    let tw = 8192u32;
    let th = 4096u32;
    let fitted = if img.width() == tw && img.height() == th {
        img.to_rgb8()
    } else {
        img.resize_exact(tw, th, FilterType::Lanczos3).to_rgb8()
    };
    let raw = fitted.as_raw();
    let wi = tw as usize;
    let hi = th as usize;
    let mut out = vec![0u8; wi * hi];
    let mut lit_px = 0u64;
    for y in 0..hi {
        for x in 0..wi {
            // 1-px coastal port dilation so Miami/Tokyo/Rotterdam harbors remain glowing.
            let mut m_dil = land_mask_8k[y * wi + x];
            if m_dil < 96 {
                let ym = y.saturating_sub(1);
                let yp = (y + 1).min(hi - 1);
                let xm = (x + wi - 1) % wi;
                let xp = (x + 1) % wi;
                m_dil = m_dil
                    .max(land_mask_8k[y * wi + xm])
                    .max(land_mask_8k[y * wi + xp])
                    .max(land_mask_8k[ym * wi + x])
                    .max(land_mask_8k[yp * wi + x]);
            }
            let p = (y * wi + x) * 3;
            let r = raw[p];
            let g = raw[p + 1];
            let b = raw[p + 2];
            let lum = 0.2126 * r as f32 + 0.7152 * g as f32 + 0.0722 * b as f32;
            // Remove NASA Black Marble's blue moonlit shaded-relief land/ice background (Antarctica ~42,51,84; Sahara ~37,34,62).
            if m_dil < 64 || r <= b.saturating_add(4) || lum < 32.0 {
                out[y * wi + x] = 0;
            } else {
                let warm = ((r as f32 - b as f32 * 0.72 - 6.0) / 140.0).clamp(0.0, 1.0);
                let bright = ((lum - 54.0) / 201.0).clamp(0.0, 1.0);
                let clean = warm.max(bright);
                let val = (clean.powf(0.86) * 255.0).round() as u8;
                out[y * wi + x] = val;
                if val > 12 {
                    lit_px += 1;
                }
            }
        }
    }
    println!(
        "[nightlights-8k] Black Marble 2016 RGB-filtered lit pixels={lit_px} ({:.3}% of Earth)",
        lit_px as f64 * 100.0 / (wi * hi) as f64
    );
    Ok(out)
}

fn write_pak(out_path: &Path, mut entries: Vec<(TileKey, Vec<u8>, u32, TileCodec)>) -> usize {
    entries.sort_by_key(|(k, _, _, _)| *k);
    if let Some(parent) = out_path.parent() {
        fs::create_dir_all(parent).expect("create earth_tiles.pak parent dir");
    }
    let file = File::create(out_path).expect("create earth_tiles.pak");
    let mut w = BufWriter::with_capacity(4 * 1024 * 1024, file);
    w.write_all(&[0u8; PAK_HEADER_BYTES]).expect("write header placeholder");

    let mut offset = PAK_HEADER_BYTES as u64;
    let mut index: Vec<PakIndexEntry> = Vec::with_capacity(entries.len());
    for (key, comp, raw_len, codec) in &entries {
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

    let mut f = fs::OpenOptions::new().write(true).open(out_path).unwrap();
    f.seek(SeekFrom::Start(0)).unwrap();
    f.write_all(&PAK_MAGIC).unwrap();
    f.write_all(&PAK_VERSION.to_le_bytes()).unwrap();
    f.write_all(&(index.len() as u64).to_le_bytes()).unwrap();
    f.write_all(&index_offset.to_le_bytes()).unwrap();
    f.write_all(&0u64.to_le_bytes()).unwrap();
    f.flush().unwrap();
    index.len()
}

fn pack_synthetic_fallback(out_path: &Path) {
    let terrain = AnalyticEarthTerrain;
    let mut entries = Vec::new();
    for face in 0u8..6u8 {
        let mut tile = Vec::with_capacity(HEIGHT_TILE_DIM * HEIGHT_TILE_DIM);
        for j in 0..HEIGHT_TILE_DIM {
            let v = j as f64 / (HEIGHT_TILE_DIM - 1) as f64;
            for i in 0..HEIGHT_TILE_DIM {
                let u = i as f64 / (HEIGHT_TILE_DIM - 1) as f64;
                let d = cube_face_to_dir(face, u, v);
                tile.push(quantize_earth_elev_m(terrain.height_m(d[2].clamp(-1.0, 1.0).asin(), d[1].atan2(d[0]))));
            }
        }
        push_height_tile(&mut entries, 0, face, 0, 0, &tile, 6);
    }
    let n = write_pak(out_path, entries);
    let bytes = fs::metadata(out_path).unwrap().len();
    eprintln!("[synthetic-fallback] Wrote {} ({n} tiles, {bytes} bytes)", out_path.display());
}

fn print_elev_stats(label: &str, stats: (f64, f64, f64, f64)) {
    println!(
        "[dem-stats] {label:18} min={:8.1} m  max={:8.1} m  mean={:8.1} m  water={:5.1}%",
        stats.0, stats.1, stats.2, stats.3
    );
}

fn main() {
    let args: Vec<String> = env::args().collect();
    let mut out_path = PathBuf::from("assets/paks/earth_tiles.pak");
    let mut upstream_dir = PathBuf::from("docs/refs/earth/upstream/earth_real");
    let mut allow_synthetic = false;
    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--out" if i + 1 < args.len() => {
                out_path = PathBuf::from(&args[i + 1]);
                i += 1;
            }
            "--upstream-dir" if i + 1 < args.len() => {
                upstream_dir = PathBuf::from(&args[i + 1]);
                i += 1;
            }
            "--synthetic-fallback" => allow_synthetic = true,
            _ => {}
        }
        i += 1;
    }

    let etopo_path = upstream_dir.join("ETOPO_2022_v1_60s_N90W180_surface.tif");
    let hgt_ksc_path = upstream_dir.join("N28W081.hgt.gz");
    let hgt_106_path = upstream_dir.join("N39W106.hgt.gz");
    let hgt_107_path = upstream_dir.join("N39W107.hgt.gz");
    let black_marble_path = upstream_dir.join("BlackMarble_2016_3km.jpg");
    let bmng_path = upstream_dir.join("world.topo.bathy.200401.3x21600x10800.jpg");

    let required = [
        &etopo_path,
        &hgt_ksc_path,
        &hgt_106_path,
        &hgt_107_path,
        &black_marble_path,
        &bmng_path,
    ];
    for p in required {
        if !p.is_file() {
            if allow_synthetic {
                eprintln!("[warn] missing {} — using explicit --synthetic-fallback", p.display());
                pack_synthetic_fallback(&out_path);
                return;
            }
            eprintln!("[error] required real Earth dataset missing: {}", p.display());
            eprintln!("        pass --synthetic-fallback ONLY for stub offline tests.");
            std::process::exit(1);
        }
    }

    let t0 = std::time::Instant::now();
    let etopo = load_etopo_2022(&etopo_path).expect("load ETOPO 2022");
    {
        let (mut mn, mut mx, mut sum, mut water) = (f64::INFINITY, f64::NEG_INFINITY, 0.0_f64, 0u64);
        for &h in &etopo.elev_m {
            let hf = h as f64;
            mn = mn.min(hf);
            mx = mx.max(hf);
            sum += hf;
            if hf <= 0.0 {
                water += 1;
            }
        }
        let n = etopo.elev_m.len() as f64;
        print_elev_stats("global_etopo2022", (mn, mx, sum / n, water as f64 * 100.0 / n));
    }

    let srtm_ksc = SrtmTile::load_hgt_gz(&hgt_ksc_path, 28, -81, &etopo).expect("load N28W081");
    let srtm_106 = SrtmTile::load_hgt_gz(&hgt_106_path, 39, -106, &etopo).expect("load N39W106");
    let srtm_107 = SrtmTile::load_hgt_gz(&hgt_107_path, 39, -107, &etopo).expect("load N39W107");

    let mut entries: Vec<(TileKey, Vec<u8>, u32, TileCodec)> = Vec::with_capacity(750);

    // 1. Global ETOPO cube pyramid L0..=L3, faces 0..6 (510 tiles, 264x264 w/ 4-texel overlap border).
    let mut g_tiles = 0usize;
    for level in 0..=EARTH_GLOBAL_CUBE_MAX_LEVEL {
        let n = 1u32 << level;
        for face in 0u8..6u8 {
            for tj in 0..n {
                for ti in 0..n {
                    let mut tile = Vec::with_capacity(HEIGHT_TILE_DIM * HEIGHT_TILE_DIM);
                    for j in 0..HEIGHT_TILE_DIM {
                        let v = ((tj as f64 + (j as f64 - 4.0) / 256.0) / n as f64).clamp(0.0, 1.0);
                        for i in 0..HEIGHT_TILE_DIM {
                            let u = ((ti as f64 + (i as f64 - 4.0) / 256.0) / n as f64).clamp(0.0, 1.0);
                            let d = cube_face_to_dir(face, u, v);
                            let lat_d = d[2].clamp(-1.0, 1.0).asin().to_degrees();
                            let lon_d = d[1].atan2(d[0]).to_degrees();
                            tile.push(quantize_earth_elev_m(etopo.sample(lat_d, lon_d)));
                        }
                    }
                    push_height_tile(&mut entries, level, face, ti, tj, &tile, 5);
                    g_tiles += 1;
                }
            }
        }
    }
    println!("[pack] global cube pyramid L0..=L{EARTH_GLOBAL_CUBE_MAX_LEVEL}: {g_tiles} tiles");

    // 2. Regional pyramids (264x264 w/ 4-texel overlap border).
    let pack_region = |entries: &mut Vec<_>,
                       label: &str,
                       face: u8,
                       min_lvl: u8,
                       max_lvl: u8,
                       c_lat: f64,
                       c_lon: f64,
                       half_span: f64,
                       sampler: &dyn Fn(f64, f64) -> f64| {
        let lat_min = c_lat - half_span;
        let lat_max = c_lat + half_span;
        let lon_min = c_lon - half_span;
        let lon_max = c_lon + half_span;
        let mut cnt = 0usize;
        let (mut mn, mut mx, mut sum, mut water, mut total) =
            (f64::INFINITY, f64::NEG_INFINITY, 0.0_f64, 0u64, 0u64);
        for level in min_lvl..=max_lvl {
            let n = 1u32 << (level - min_lvl);
            for tj in 0..n {
                for ti in 0..n {
                    let mut tile = Vec::with_capacity(HEIGHT_TILE_DIM * HEIGHT_TILE_DIM);
                    for j in 0..HEIGHT_TILE_DIM {
                        let v = ((tj as f64 + (j as f64 - 4.0) / 256.0) / n as f64).clamp(0.0, 1.0);
                        let lat_d = lat_max - v * (lat_max - lat_min);
                        for i in 0..HEIGHT_TILE_DIM {
                            let u = ((ti as f64 + (i as f64 - 4.0) / 256.0) / n as f64).clamp(0.0, 1.0);
                            let lon_d = lon_min + u * (lon_max - lon_min);
                            let h = sampler(lat_d, lon_d);
                            if level == max_lvl && i >= 4 && i < 260 && j >= 4 && j < 260 {
                                mn = mn.min(h);
                                mx = mx.max(h);
                                sum += h;
                                if h <= 0.0 {
                                    water += 1;
                                }
                                total += 1;
                            }
                            tile.push(quantize_earth_elev_m(h));
                        }
                    }
                    push_height_tile(entries, level, face, ti, tj, &tile, 5);
                    cnt += 1;
                }
            }
        }
        print_elev_stats(label, (mn, mx, sum / total.max(1) as f64, water as f64 * 100.0 / total.max(1) as f64));
        println!("[pack] region {label} face={face} L{min_lvl}..=L{max_lvl}: {cnt} tiles");
    };

    pack_region(
        &mut entries,
        "ksc_lc39a",
        EARTH_KSC_FACE,
        EARTH_KSC_MIN_LEVEL,
        EARTH_KSC_MAX_LEVEL,
        EARTH_KSC_CENTER_LAT_DEG,
        EARTH_KSC_CENTER_LON_DEG,
        EARTH_KSC_HALF_SPAN_DEG,
        &|lat, lon| {
            if srtm_ksc.contains(lat, lon) {
                srtm_ksc.sample(lat, lon)
            } else {
                etopo.sample(lat, lon)
            }
        },
    );
    pack_region(
        &mut entries,
        "pacific_splash",
        EARTH_PACIFIC_FACE,
        EARTH_PACIFIC_MIN_LEVEL,
        EARTH_PACIFIC_MAX_LEVEL,
        EARTH_PACIFIC_CENTER_LAT_DEG,
        EARTH_PACIFIC_CENTER_LON_DEG,
        EARTH_PACIFIC_HALF_SPAN_DEG,
        &|lat, lon| etopo.sample(lat, lon),
    );
    pack_region(
        &mut entries,
        "rocky_mountains",
        EARTH_ROCKIES_FACE,
        EARTH_ROCKIES_MIN_LEVEL,
        EARTH_ROCKIES_MAX_LEVEL,
        EARTH_ROCKIES_CENTER_LAT_DEG,
        EARTH_ROCKIES_CENTER_LON_DEG,
        EARTH_ROCKIES_HALF_SPAN_DEG,
        &|lat, lon| {
            if srtm_106.contains(lat, lon) {
                srtm_106.sample(lat, lon)
            } else if srtm_107.contains(lat, lon) {
                srtm_107.sample(lat, lon)
            } else {
                etopo.sample(lat, lon)
            }
        },
    );

    // 3. Global 8192x4096 BC4 sharp ETOPO land/water mask (face=21) & Black Marble nightlights (face=20).
    let land_mask_8k = build_global_land_mask_8k(&etopo);
    let night_8k = build_nightlights_8k_masked(&black_marble_path, &land_mask_8k)
        .expect("build nightlights 8K");
    push_bc4_strip_pyramid(&mut entries, EARTH_LANDMASK_FACE, 8192, 4096, land_mask_8k, 5);
    push_bc4_strip_pyramid(&mut entries, EARTH_NIGHTLIGHTS_FACE, 8192, 4096, night_8k, 5);

    // 4. Regional 1024x1024 BC7 albedo + KSC SRTM R8 water mask.
    let (ksc_mask, ksc_ebck) = build_ksc_water_mask_and_albedo(&bmng_path, &etopo, &srtm_ksc)
        .expect("build KSC regional maps");
    let rockies_ebck = build_rockies_albedo(&bmng_path, &srtm_106, &srtm_107, &etopo)
        .expect("build Rockies regional albedo");

    entries.push((
        TileKey::new(TileKind::AlbedoBc1, 0, EARTH_KSC_ALBEDO_FACE, 0, 0),
        zstd::bulk::compress(&ksc_ebck, 5).expect("zstd ksc ebck"),
        ksc_ebck.len() as u32,
        TileCodec::RawZstd,
    ));
    entries.push((
        TileKey::new(TileKind::AlbedoBc1, 1, EARTH_KSC_ALBEDO_FACE, 0, 0),
        zstd::bulk::compress(&ksc_mask, 5).expect("zstd ksc mask"),
        ksc_mask.len() as u32,
        TileCodec::RawZstd,
    ));
    entries.push((
        TileKey::new(TileKind::AlbedoBc1, 0, EARTH_ROCKIES_ALBEDO_FACE, 0, 0),
        zstd::bulk::compress(&rockies_ebck, 5).expect("zstd rockies ebck"),
        rockies_ebck.len() as u32,
        TileCodec::RawZstd,
    ));

    let tile_count = write_pak(&out_path, entries);
    let total_bytes = fs::metadata(&out_path).unwrap().len();
    println!(
        "[done] Wrote {} ({tile_count} tiles, {total_bytes} bytes = {:.2} MiB, NVPK v{}, {:.1}s)",
        out_path.display(),
        total_bytes as f64 / (1024.0 * 1024.0),
        PAK_VERSION,
        t0.elapsed().as_secs_f64()
    );
}
