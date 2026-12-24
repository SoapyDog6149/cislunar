//! Step 5 CLI: Pack lossless L0-L8 height (delta-R16 + zstd) and/or L0-L7 albedo (BC1 + zstd)
//! tiles into indexed NVPK .pak archives and benchmark background worker-thread decode latency.
//!
//! Usage:
//!   pak_tiles pack-height <tiles_root> <out.pak> [--levels 0..=8] [--zstd-level 5] [--workers 6]
//!   pak_tiles pack-albedo <tiles_root> <out.pak> [--levels 0..=7] [--zstd-level 3] [--workers 6]
//!   pak_tiles bench <archive.pak> [--samples 2000] [--workers 4]

use std::collections::VecDeque;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Instant;

use render::pak::{
    compress_tile, PakDecodePool, TileCodec, TileKey, TileKind, TilePakReader, TilePakWriter,
    HEIGHT_TILE_RAW_BYTES,
};

const FACES: [&str; 6] = ["+X", "-X", "+Y", "-Y", "+Z", "-Z"];
const KTX2_HEIGHT_HDR_BYTES: usize = 200;

fn parse_flag(args: &[String], name: &str) -> Option<String> {
    args.windows(2).find(|w| w[0] == name).map(|w| w[1].clone())
}

fn parse_level_range(s: &str, default_max: u8) -> (u8, u8) {
    if let Some((a, b)) = s.split_once("..=") {
        if let (Ok(lo), Ok(hi)) = (a.parse::<u8>(), b.parse::<u8>()) {
            return (lo, hi);
        }
    }
    if let Some((a, b)) = s.split_once('-') {
        if let (Ok(lo), Ok(hi)) = (a.parse::<u8>(), b.parse::<u8>()) {
            return (lo, hi);
        }
    }
    (0, default_max)
}

fn collect_jobs(
    root: &Path,
    subdir: &str,
    kind: TileKind,
    min_lv: u8,
    max_lv: u8,
) -> Vec<(TileKey, PathBuf)> {
    let mut jobs = Vec::new();
    for lv in min_lv..=max_lv {
        let n = 1u32 << lv;
        for (fi, face) in FACES.iter().enumerate() {
            let face_dir = root.join(subdir).join(format!("L{lv}")).join(format!("face_{face}"));
            if !face_dir.is_dir() {
                continue;
            }
            for tj in 0..n {
                for ti in 0..n {
                    let p = face_dir.join(format!("{ti}_{tj}.ktx2"));
                    if p.is_file() {
                        jobs.push((TileKey::new(kind, lv, fi as u8, ti, tj), p));
                    }
                }
            }
        }
    }
    jobs
}

fn run_pack(kind: TileKind, root: &Path, out_pak: &Path, min_lv: u8, max_lv: u8, zstd_level: i32, workers: usize) {
    let subdir = match kind {
        TileKind::HeightR16 => "height_r16",
        TileKind::AlbedoBc1 => "albedo_bc1",
    };
    let t0 = Instant::now();
    let jobs = collect_jobs(root, subdir, kind, min_lv, max_lv);
    let total = jobs.len();
    println!(
        "pak_tiles: kind={kind:?} root={} levels=L{min_lv}..=L{max_lv} tiles={total} zstd={zstd_level} workers={workers}",
        root.display()
    );
    if total == 0 {
        eprintln!("pak_tiles: no tiles found!");
        std::process::exit(1);
    }

    let queue = Arc::new(Mutex::new(VecDeque::from(jobs)));
    let (tx, rx) = std::sync::mpsc::sync_channel::<(TileKey, Vec<u8>, u32, TileCodec, u64)>(workers * 32);

    let mut handles = Vec::with_capacity(workers);
    for _ in 0..workers {
        let q = Arc::clone(&queue);
        let tx = tx.clone();
        handles.push(thread::spawn(move || loop {
            let next = q.lock().unwrap().pop_front();
            let Some((key, path)) = next else {
                break;
            };
            let file_bytes = match std::fs::read(&path) {
                Ok(b) => b,
                Err(_) => continue,
            };
            let file_len = file_bytes.len() as u64;
            let raw_slice: &[u8] = match kind {
                TileKind::HeightR16 => {
                    if file_bytes.len() < KTX2_HEIGHT_HDR_BYTES + HEIGHT_TILE_RAW_BYTES {
                        continue;
                    }
                    let start = file_bytes.len() - HEIGHT_TILE_RAW_BYTES;
                    &file_bytes[start..]
                }
                TileKind::AlbedoBc1 => &file_bytes,
            };
            if let Ok((comp, codec)) = compress_tile(kind, raw_slice, zstd_level) {
                if tx.send((key, comp, raw_slice.len() as u32, codec, file_len)).is_err() {
                    break;
                }
            }
        }));
    }
    drop(tx);

    if let Some(parent) = out_pak.parent() {
        let _ = std::fs::create_dir_all(parent);
    }
    let mut writer = TilePakWriter::create(out_pak).expect("create pak");
    let mut written = 0usize;
    let mut raw_payload_bytes = 0u64;
    let mut raw_file_bytes = 0u64;

    for (key, comp, raw_len, codec, file_len) in rx {
        writer
            .write_compressed_entry(key, &comp, raw_len, codec)
            .expect("write entry");
        raw_payload_bytes += raw_len as u64;
        raw_file_bytes += file_len;
        written += 1;
        if written % 25_000 == 0 || written == total {
            let dt = t0.elapsed().as_secs_f64();
            println!(
                "  packed {written}/{total} ({:.1}%) raw={:.2} GB in {:.1}s ({:.0} tiles/s)",
                100.0 * written as f64 / total as f64,
                raw_payload_bytes as f64 / 1e9,
                dt,
                written as f64 / dt.max(1e-3),
            );
        }
    }

    for h in handles {
        let _ = h.join();
    }

    let (pak_bytes, entry_count) = writer.finish().expect("finish pak");
    let ratio_payload = raw_payload_bytes as f64 / pak_bytes.max(1) as f64;
    let ratio_files = raw_file_bytes as f64 / pak_bytes.max(1) as f64;
    println!(
        "DONE {} entries={} raw_files={} B ({:.3} GB) raw_payload={} B ({:.3} GB) pak={} B ({:.3} GB) ratio={:.2}x (files {:.2}x) in {:.1}s",
        out_pak.display(),
        entry_count,
        raw_file_bytes,
        raw_file_bytes as f64 / 1e9,
        raw_payload_bytes,
        raw_payload_bytes as f64 / 1e9,
        pak_bytes,
        pak_bytes as f64 / 1e9,
        ratio_payload,
        ratio_files,
        t0.elapsed().as_secs_f64(),
    );
}

fn run_bench(pak_path: &Path, samples: usize, workers: usize) {
    let reader = Arc::new(TilePakReader::open(pak_path).expect("open pak"));
    let total = reader.entry_count();
    let n = samples.min(total).max(1);
    let step = (total / n).max(1);
    let mut keys = Vec::with_capacity(n);
    for i in 0..n {
        if let Some(e) = reader.entry_at((i * step) % total) {
            keys.push(e.key);
        }
    }
    let pool = PakDecodePool::new(vec![reader], workers);
    let t0 = Instant::now();
    let decoded = pool.decode_batch_parallel(&keys);
    let wall = t0.elapsed();

    let mut us: Vec<f64> = decoded
        .iter()
        .map(|d| d.decode_time.as_secs_f64() * 1e6)
        .collect();
    if us.is_empty() {
        eprintln!("BENCH {}: no tiles decoded", pak_path.display());
        return;
    }
    us.sort_by(f64::total_cmp);
    let mean = us.iter().sum::<f64>() / us.len() as f64;
    let p50 = us[us.len() / 2];
    let p95 = us[(us.len() * 95) / 100];
    let p99 = us[(us.len() * 99) / 100];
    println!(
        "BENCH {} samples={} workers={} wall={:.2}ms ({:.0} tiles/s) per-tile decode: mean={:.1}us p50={:.1}us p95={:.1}us p99={:.1}us",
        pak_path.display(),
        decoded.len(),
        workers,
        wall.as_secs_f64() * 1e3,
        decoded.len() as f64 / wall.as_secs_f64().max(1e-6),
        mean,
        p50,
        p95,
        p99,
    );
}

fn run_verify(pak_path: &Path, workers: usize, spot_diff_l8: Option<&Path>) {
    use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
    let t0 = Instant::now();
    let reader = Arc::new(TilePakReader::open(pak_path).expect("open pak"));
    let total = reader.entry_count();
    println!(
        "VERIFY {} entries={} size={:.3} GB workers={workers}",
        pak_path.display(),
        total,
        reader.file_bytes() as f64 / 1e9
    );

    let next_idx = Arc::new(AtomicUsize::new(0));
    let ok_count = Arc::new(AtomicUsize::new(0));
    let err_count = Arc::new(AtomicUsize::new(0));
    let height_count = Arc::new(AtomicUsize::new(0));
    let albedo_count = Arc::new(AtomicUsize::new(0));
    let total_raw_bytes = Arc::new(AtomicU64::new(0));
    let ktx2_magic: [u8; 12] = [0xAB, 0x4B, 0x54, 0x58, 0x20, 0x32, 0x30, 0xBB, 0x0D, 0x0A, 0x1A, 0x0A];

    let mut handles = Vec::with_capacity(workers);
    for _ in 0..workers {
        let r = Arc::clone(&reader);
        let idx = Arc::clone(&next_idx);
        let ok = Arc::clone(&ok_count);
        let err = Arc::clone(&err_count);
        let hc = Arc::clone(&height_count);
        let ac = Arc::clone(&albedo_count);
        let trb = Arc::clone(&total_raw_bytes);
        handles.push(thread::spawn(move || loop {
            let start = idx.fetch_add(256, Ordering::Relaxed);
            if start >= total {
                break;
            }
            let end = (start + 256).min(total);
            for i in start..end {
                let Some(entry) = r.entry_at(i) else {
                    err.fetch_add(1, Ordering::Relaxed);
                    continue;
                };
                match r.read_and_decode(entry.key) {
                    Ok(Some(data)) => {
                        let valid = if data.len() != entry.raw_len as usize {
                            false
                        } else if entry.key.kind_u8() == TileKind::HeightR16 as u8 {
                            hc.fetch_add(1, Ordering::Relaxed);
                            data.len() == HEIGHT_TILE_RAW_BYTES
                        } else if entry.key.kind_u8() == TileKind::AlbedoBc1 as u8 {
                            ac.fetch_add(1, Ordering::Relaxed);
                            data.len() >= 12 && data[..12] == ktx2_magic
                        } else {
                            false
                        };
                        if valid {
                            ok.fetch_add(1, Ordering::Relaxed);
                            trb.fetch_add(data.len() as u64, Ordering::Relaxed);
                        } else {
                            eprintln!("VERIFY FAIL payload mismatch at idx={i} key={:?} len={} expected={}", entry.key, data.len(), entry.raw_len);
                            err.fetch_add(1, Ordering::Relaxed);
                        }
                    }
                    Ok(None) => {
                        eprintln!("VERIFY FAIL missing key at idx={i} key={:?}", entry.key);
                        err.fetch_add(1, Ordering::Relaxed);
                    }
                    Err(e) => {
                        eprintln!("VERIFY FAIL decode error at idx={i} key={:?}: {e}", entry.key);
                        err.fetch_add(1, Ordering::Relaxed);
                    }
                }
            }
        }));
    }
    for h in handles {
        h.join().unwrap();
    }

    let ok = ok_count.load(Ordering::Relaxed);
    let errs = err_count.load(Ordering::Relaxed);
    let hc = height_count.load(Ordering::Relaxed);
    let ac = albedo_count.load(Ordering::Relaxed);
    let raw_b = total_raw_bytes.load(Ordering::Relaxed);
    println!(
        "VERIFY RESULT {} ok={ok}/{total} errors={errs} height={hc} albedo={ac} total_raw={} B ({:.3} GB) in {:.2}s",
        pak_path.display(),
        raw_b,
        raw_b as f64 / 1e9,
        t0.elapsed().as_secs_f64()
    );
    if errs > 0 || ok != total {
        std::process::exit(1);
    }

    if let Some(l8_dir) = spot_diff_l8 {
        // Stratified >= 200 L8 tiles across all 6 cube faces:
        // 4 corners + 12 seam-edge tiles + 20 interior tiles = 36 per face = 216 tiles total
        let coords: [(u32, u32); 36] = [
            // 4 corners
            (0, 0), (255, 0), (0, 255), (255, 255),
            // 12 seam edges (top/bottom/left/right)
            (1, 0), (64, 0), (191, 0),
            (1, 255), (128, 255), (254, 255),
            (0, 1), (0, 128), (0, 254),
            (255, 1), (255, 128), (255, 254),
            // 20 stratified interior tiles
            (17, 23), (32, 96), (48, 200), (64, 64), (80, 160),
            (99, 13), (111, 222), (127, 127), (128, 128), (140, 45),
            (155, 180), (170, 90), (185, 240), (192, 64), (205, 150),
            (215, 30), (225, 210), (235, 115), (244, 199), (250, 50),
        ];
        let mut checked = 0usize;
        let mut mismatches = 0usize;
        for (fi, face) in FACES.iter().enumerate() {
            for &(ti, tj) in &coords {
                let ktx_path = l8_dir.join(format!("face_{face}")).join(format!("{ti}_{tj}.ktx2"));
                let file_bytes = std::fs::read(&ktx_path).unwrap_or_else(|e| {
                    panic!("spot-diff read {} failed: {e}", ktx_path.display())
                });
                let expected = &file_bytes[file_bytes.len() - HEIGHT_TILE_RAW_BYTES..];
                let key = TileKey::new(TileKind::HeightR16, 8, fi as u8, ti, tj);
                let decoded = reader
                    .read_and_decode(key)
                    .expect("decode error")
                    .expect("tile missing in pak");
                if decoded.as_slice() != expected {
                    eprintln!("SPOT-DIFF MISMATCH face={face} ({ti},{tj})");
                    mismatches += 1;
                }
                checked += 1;
            }
        }
        println!("SPOT-DIFF L8 checked={checked} mismatches={mismatches} (6 faces x 36 stratified corner/seam/interior tiles)");
        if mismatches > 0 {
            std::process::exit(1);
        }
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.len() < 2 {
        eprintln!("Usage: pak_tiles <pack-height|pack-albedo|bench|verify> ...");
        std::process::exit(2);
    }
    let cmd = args[0].as_str();
    let workers = parse_flag(&args, "--workers")
        .and_then(|s| s.parse::<usize>().ok())
        .unwrap_or(6);

    match cmd {
        "pack-height" => {
            let root = PathBuf::from(&args[1]);
            let out = PathBuf::from(&args[2]);
            let (lo, hi) = parse_flag(&args, "--levels")
                .map(|s| parse_level_range(&s, 8))
                .unwrap_or((0, 8));
            let zlvl = parse_flag(&args, "--zstd-level")
                .and_then(|s| s.parse::<i32>().ok())
                .unwrap_or(5);
            run_pack(TileKind::HeightR16, &root, &out, lo, hi, zlvl, workers);
        }
        "pack-albedo" => {
            let root = PathBuf::from(&args[1]);
            let out = PathBuf::from(&args[2]);
            let (lo, hi) = parse_flag(&args, "--levels")
                .map(|s| parse_level_range(&s, 7))
                .unwrap_or((0, 7));
            let zlvl = parse_flag(&args, "--zstd-level")
                .and_then(|s| s.parse::<i32>().ok())
                .unwrap_or(3);
            run_pack(TileKind::AlbedoBc1, &root, &out, lo, hi, zlvl, workers);
        }
        "bench" => {
            let pak = PathBuf::from(&args[1]);
            let samples = parse_flag(&args, "--samples")
                .and_then(|s| s.parse::<usize>().ok())
                .unwrap_or(2000);
            run_bench(&pak, samples, workers);
        }
        "verify" => {
            let pak = PathBuf::from(&args[1]);
            let spot = parse_flag(&args, "--spot-diff-l8").map(PathBuf::from);
            run_verify(&pak, workers, spot.as_deref());
        }
        _ => {
            eprintln!("Unknown command: {cmd}");
            std::process::exit(2);
        }
    }
}
