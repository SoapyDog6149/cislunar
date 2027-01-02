//! Step 5: Lossless indexed `zstd` `.pak` container for lunar height & albedo tile pyramids,
//! with adjacent-texel 2D planar `delta-R16` encoding and background CPU worker-thread decompression.
//!
//! Container layout (`NVPK` v1):
//! - Header (32 bytes, little-endian):
//!   - `magic: [u8; 4]` = `b"NVPK"`
//!   - `version: u32` = `1`
//!   - `entry_count: u64`
//!   - `index_offset: u64`
//!   - `reserved: u64` = `0`
//! - Compressed tile payloads back-to-back starting at offset 32.
//! - Sorted index table at `index_offset` (`entry_count * 28` bytes, sorted by `TileKey` for O(log N) binary search):
//!   - `key: u64`
//!   - `offset: u64`
//!   - `compressed_len: u32`
//!   - `raw_len: u32`
//!   - `codec: u32` (`0 = RawZstd`, `1 = DeltaR16Planar2DZstd`)

use std::collections::VecDeque;
use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use memmap2::Mmap;

pub const PAK_MAGIC: [u8; 4] = *b"NVPK";
pub const PAK_VERSION: u32 = 1;
pub const PAK_HEADER_BYTES: usize = 32;
pub const PAK_INDEX_ENTRY_BYTES: usize = 28;

pub const HEIGHT_TILE_DIM: usize = 264;
pub const HEIGHT_TILE_RAW_BYTES: usize = HEIGHT_TILE_DIM * HEIGHT_TILE_DIM * 2; // 139,392
/// Safety cap on any single decompressed tile payload (16 MiB) to prevent corrupt-header OOM.
pub const MAX_TILE_RAW_BYTES: usize = 16 * 1024 * 1024;

/// Tile data kind stored in the `.pak` index key.
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum TileKind {
    /// Lossless 264x264 R16Unorm height tile (raw little-endian u16 payload, 139,392 bytes).
    HeightR16 = 0,
    /// Packed 256x256 BC1 sRGB albedo KTX2 tile (complete KTX2 bytes or raw payload).
    AlbedoBc1 = 1,
}

impl TileKind {
    pub fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::HeightR16),
            1 => Some(Self::AlbedoBc1),
            _ => None,
        }
    }
}

/// Compression codec stored per index entry.
#[repr(u32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TileCodec {
    RawZstd = 0,
    DeltaR16Planar2DZstd = 1,
}

impl TileCodec {
    pub fn from_u32(v: u32) -> Option<Self> {
        match v {
            0 => Some(Self::RawZstd),
            1 => Some(Self::DeltaR16Planar2DZstd),
            _ => None,
        }
    }
}

/// Compact 64-bit tile key: `(kind << 56) | (level << 48) | (face << 40) | (ti << 20) | tj`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct TileKey(pub u64);

impl TileKey {
    pub const fn new(kind: TileKind, level: u8, face: u8, ti: u32, tj: u32) -> Self {
        let v = ((kind as u64) << 56)
            | ((level as u64) << 48)
            | ((face as u64) << 40)
            | (((ti as u64) & 0xF_FFFF) << 20)
            | ((tj as u64) & 0xF_FFFF);
        Self(v)
    }

    pub const fn kind_u8(self) -> u8 {
        (self.0 >> 56) as u8
    }

    pub const fn level(self) -> u8 {
        ((self.0 >> 48) & 0xFF) as u8
    }

    pub const fn face(self) -> u8 {
        ((self.0 >> 40) & 0xFF) as u8
    }

    pub const fn ti(self) -> u32 {
        ((self.0 >> 20) & 0xF_FFFF) as u32
    }

    pub const fn tj(self) -> u32 {
        (self.0 & 0xF_FFFF) as u32
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PakIndexEntry {
    pub key: TileKey,
    pub offset: u64,
    pub compressed_len: u32,
    pub raw_len: u32,
    pub codec: u32,
}

impl PakIndexEntry {
    pub fn write_le(&self, out: &mut [u8; PAK_INDEX_ENTRY_BYTES]) {
        out[0..8].copy_from_slice(&self.key.0.to_le_bytes());
        out[8..16].copy_from_slice(&self.offset.to_le_bytes());
        out[16..20].copy_from_slice(&self.compressed_len.to_le_bytes());
        out[20..24].copy_from_slice(&self.raw_len.to_le_bytes());
        out[24..28].copy_from_slice(&self.codec.to_le_bytes());
    }

    pub fn read_le(src: &[u8]) -> Self {
        Self {
            key: TileKey(u64::from_le_bytes(src[0..8].try_into().unwrap())),
            offset: u64::from_le_bytes(src[8..16].try_into().unwrap()),
            compressed_len: u32::from_le_bytes(src[16..20].try_into().unwrap()),
            raw_len: u32::from_le_bytes(src[20..24].try_into().unwrap()),
            codec: u32::from_le_bytes(src[24..28].try_into().unwrap()),
        }
    }
}

/// Lossless adjacent-texel 2D planar `delta-R16` + zigzag + byte-plane split encoder.
/// Input: `dim * dim * 2` little-endian u16 bytes. Output: same byte length, ready for `zstd`.
pub fn encode_height_r16_delta(raw_le_u16: &[u8], dim: usize) -> Vec<u8> {
    let n = dim * dim;
    assert_eq!(raw_le_u16.len(), n * 2, "height tile byte count mismatch");
    let mut vals = vec![0u16; n];
    for (i, ch) in raw_le_u16.chunks_exact(2).enumerate() {
        vals[i] = u16::from_le_bytes([ch[0], ch[1]]);
    }
    let mut out = vec![0u8; n * 2];
    let (lo_plane, hi_plane) = out.split_at_mut(n);

    for y in 0..dim {
        let row = y * dim;
        for x in 0..dim {
            let idx = row + x;
            let cur = vals[idx];
            let pred = match (x, y) {
                (0, 0) => 0u16,
                (x, 0) => vals[x - 1],
                (0, y) => vals[(y - 1) * dim],
                (x, y) => {
                    let a = vals[row + x - 1];
                    let b = vals[(y - 1) * dim + x];
                    let c = vals[(y - 1) * dim + x - 1];
                    a.wrapping_add(b).wrapping_sub(c)
                }
            };
            let diff = cur.wrapping_sub(pred) as i16;
            let zz = ((diff << 1) ^ (diff >> 15)) as u16;
            lo_plane[idx] = (zz & 0xFF) as u8;
            hi_plane[idx] = (zz >> 8) as u8;
        }
    }
    out
}

/// Bit-exact inverse of `encode_height_r16_delta`, returning `dim * dim * 2` little-endian u16 bytes.
pub fn decode_height_r16_delta(encoded: &[u8], dim: usize) -> io::Result<Vec<u8>> {
    let n = dim * dim;
    if encoded.len() != n * 2 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            format!("delta-R16 payload length {} != {}", encoded.len(), n * 2),
        ));
    }
    let (lo_plane, hi_plane) = encoded.split_at(n);
    let mut vals = vec![0u16; n];
    let mut out = vec![0u8; n * 2];

    for y in 0..dim {
        let row = y * dim;
        for x in 0..dim {
            let idx = row + x;
            let zz = (lo_plane[idx] as u16) | ((hi_plane[idx] as u16) << 8);
            let diff = ((zz >> 1) as i16) ^ (-((zz & 1) as i16));
            let pred = match (x, y) {
                (0, 0) => 0u16,
                (x, 0) => vals[x - 1],
                (0, y) => vals[(y - 1) * dim],
                (x, y) => {
                    let a = vals[row + x - 1];
                    let b = vals[(y - 1) * dim + x];
                    let c = vals[(y - 1) * dim + x - 1];
                    a.wrapping_add(b).wrapping_sub(c)
                }
            };
            let cur = pred.wrapping_add(diff as u16);
            vals[idx] = cur;
            let le = cur.to_le_bytes();
            out[idx * 2] = le[0];
            out[idx * 2 + 1] = le[1];
        }
    }
    Ok(out)
}

/// Compress a single tile payload using the appropriate lossless codec.
pub fn compress_tile(kind: TileKind, raw: &[u8], zstd_level: i32) -> io::Result<(Vec<u8>, TileCodec)> {
    match kind {
        TileKind::HeightR16 => {
            let delta = encode_height_r16_delta(raw, HEIGHT_TILE_DIM);
            let comp = zstd::bulk::compress(&delta, zstd_level)?;
            Ok((comp, TileCodec::DeltaR16Planar2DZstd))
        }
        TileKind::AlbedoBc1 => {
            let comp = zstd::bulk::compress(raw, zstd_level)?;
            Ok((comp, TileCodec::RawZstd))
        }
    }
}

/// Decompress a single tile payload back to exact original bytes.
pub fn decompress_tile(comp: &[u8], raw_len: usize, codec: TileCodec) -> io::Result<Vec<u8>> {
    if raw_len > MAX_TILE_RAW_BYTES {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            format!("tile raw_len {raw_len} exceeds safety cap {MAX_TILE_RAW_BYTES}"),
        ));
    }
    let decomp = zstd::bulk::decompress(comp, raw_len)?;
    match codec {
        TileCodec::RawZstd => {
            if decomp.len() != raw_len {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    format!("raw zstd length {} != expected {raw_len}", decomp.len()),
                ));
            }
            Ok(decomp)
        }
        TileCodec::DeltaR16Planar2DZstd => decode_height_r16_delta(&decomp, HEIGHT_TILE_DIM),
    }
}

/// Single-pass streaming writer for `.pak` archives.
pub struct TilePakWriter {
    writer: BufWriter<File>,
    offset: u64,
    entries: Vec<PakIndexEntry>,
}

impl TilePakWriter {
    pub fn create(path: impl AsRef<Path>) -> io::Result<Self> {
        let file = File::create(path)?;
        let mut writer = BufWriter::with_capacity(4 * 1024 * 1024, file);
        // Write placeholder header; finalized on finish().
        writer.write_all(&[0u8; PAK_HEADER_BYTES])?;
        Ok(Self {
            writer,
            offset: PAK_HEADER_BYTES as u64,
            entries: Vec::new(),
        })
    }

    pub fn write_compressed_entry(
        &mut self,
        key: TileKey,
        compressed: &[u8],
        raw_len: u32,
        codec: TileCodec,
    ) -> io::Result<()> {
        let comp_len = u32::try_from(compressed.len()).map_err(|_| {
            io::Error::new(io::ErrorKind::InvalidInput, "compressed tile exceeds u32::MAX")
        })?;
        let off = self.offset;
        self.writer.write_all(compressed)?;
        self.offset = self.offset.checked_add(compressed.len() as u64).ok_or_else(|| {
            io::Error::new(io::ErrorKind::InvalidInput, "pak file offset overflow")
        })?;
        self.entries.push(PakIndexEntry {
            key,
            offset: off,
            compressed_len: comp_len,
            raw_len,
            codec: codec as u32,
        });
        Ok(())
    }

    pub fn finish(mut self) -> io::Result<(u64, usize)> {
        self.entries.sort_unstable_by_key(|e| e.key);
        let index_offset = self.offset;
        let mut buf = [0u8; PAK_INDEX_ENTRY_BYTES];
        for entry in &self.entries {
            entry.write_le(&mut buf);
            self.writer.write_all(&buf)?;
        }
        let total_bytes = index_offset + (self.entries.len() as u64) * (PAK_INDEX_ENTRY_BYTES as u64);
        self.writer.flush()?;

        use std::io::{Seek, SeekFrom};
        let mut file = self.writer.into_inner().map_err(|e| e.into_error())?;
        file.seek(SeekFrom::Start(0))?;
        let mut hdr = [0u8; PAK_HEADER_BYTES];
        hdr[0..4].copy_from_slice(&PAK_MAGIC);
        hdr[4..8].copy_from_slice(&PAK_VERSION.to_le_bytes());
        hdr[8..16].copy_from_slice(&(self.entries.len() as u64).to_le_bytes());
        hdr[16..24].copy_from_slice(&index_offset.to_le_bytes());
        file.write_all(&hdr)?;
        file.flush()?;
        Ok((total_bytes, self.entries.len()))
    }
}

/// Lock-free, mmap-backed `.pak` archive reader supporting concurrent worker-thread reads.
pub struct TilePakReader {
    mmap: Mmap,
    entry_count: usize,
    index_offset: usize,
    path: PathBuf,
}

impl TilePakReader {
    pub fn open(path: impl AsRef<Path>) -> io::Result<Self> {
        let path_buf = path.as_ref().to_path_buf();
        let file = File::open(&path_buf)?;
        let mmap = unsafe { Mmap::map(&file)? };
        if mmap.len() < PAK_HEADER_BYTES {
            return Err(io::Error::new(io::ErrorKind::InvalidData, "pak too small"));
        }
        if mmap[0..4] != PAK_MAGIC {
            return Err(io::Error::new(io::ErrorKind::InvalidData, "bad pak magic"));
        }
        let version = u32::from_le_bytes(mmap[4..8].try_into().unwrap());
        if version != PAK_VERSION {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("unsupported pak version {version}"),
            ));
        }
        let entry_count = usize::try_from(u64::from_le_bytes(mmap[8..16].try_into().unwrap()))
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidData, "pak entry_count overflow"))?;
        let index_offset = usize::try_from(u64::from_le_bytes(mmap[16..24].try_into().unwrap()))
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidData, "pak index_offset overflow"))?;
        if index_offset < PAK_HEADER_BYTES || index_offset > mmap.len() {
            return Err(io::Error::new(io::ErrorKind::InvalidData, "pak index_offset out of bounds"));
        }
        let table_bytes = entry_count
            .checked_mul(PAK_INDEX_ENTRY_BYTES)
            .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "pak index table overflow"))?;
        let needed = index_offset
            .checked_add(table_bytes)
            .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "pak index overflow"))?;
        if needed > mmap.len() {
            return Err(io::Error::new(io::ErrorKind::InvalidData, "pak index truncated"));
        }
        Ok(Self {
            mmap,
            entry_count,
            index_offset,
            path: path_buf,
        })
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    pub fn entry_count(&self) -> usize {
        self.entry_count
    }

    pub fn file_bytes(&self) -> usize {
        self.mmap.len()
    }

    fn index_entry_at(&self, idx: usize) -> PakIndexEntry {
        let start = self.index_offset + idx * PAK_INDEX_ENTRY_BYTES;
        PakIndexEntry::read_le(&self.mmap[start..start + PAK_INDEX_ENTRY_BYTES])
    }

    /// O(log N) binary search over the sorted on-disk index table.
    pub fn find(&self, key: TileKey) -> Option<PakIndexEntry> {
        let mut lo = 0usize;
        let mut hi = self.entry_count;
        while lo < hi {
            let mid = lo + (hi - lo) / 2;
            let e = self.index_entry_at(mid);
            if e.key < key {
                lo = mid + 1;
            } else if e.key > key {
                hi = mid;
            } else {
                return Some(e);
            }
        }
        None
    }

    pub fn entry_at(&self, idx: usize) -> Option<PakIndexEntry> {
        if idx < self.entry_count {
            Some(self.index_entry_at(idx))
        } else {
            None
        }
    }

    /// Decode a tile directly on the calling thread (used by background worker threads).
    pub fn read_and_decode(&self, key: TileKey) -> io::Result<Option<Vec<u8>>> {
        let Some(entry) = self.find(key) else {
            return Ok(None);
        };
        let start = usize::try_from(entry.offset)
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidData, "pak entry offset overflow"))?;
        let end = start
            .checked_add(entry.compressed_len as usize)
            .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "pak entry length overflow"))?;
        if start < PAK_HEADER_BYTES || end > self.index_offset {
            return Err(io::Error::new(io::ErrorKind::InvalidData, "pak entry out of bounds"));
        }
        let codec = TileCodec::from_u32(entry.codec).ok_or_else(|| {
            io::Error::new(io::ErrorKind::InvalidData, format!("unknown codec {}", entry.codec))
        })?;
        let data = decompress_tile(&self.mmap[start..end], entry.raw_len as usize, codec)?;
        Ok(Some(data))
    }
}

/// Decoded tile returned from a background CPU worker thread.
pub struct DecodedTile {
    pub key: TileKey,
    pub bytes: Option<Vec<u8>>,
    pub decode_time: Duration,
}

struct PoolState {
    jobs: VecDeque<TileKey>,
    shutdown: bool,
}

/// Background CPU worker-thread decompression pool (zero main-thread I/O or zstd stalls).
pub struct PakDecodePool {
    readers: Arc<Vec<Arc<TilePakReader>>>,
    state: Arc<(Mutex<PoolState>, Condvar)>,
    ready: Arc<Mutex<VecDeque<DecodedTile>>>,
    workers: Vec<JoinHandle<()>>,
}

impl PakDecodePool {
    pub fn new(readers: Vec<Arc<TilePakReader>>, num_workers: usize) -> Self {
        let readers = Arc::new(readers);
        let state = Arc::new((
            Mutex::new(PoolState {
                jobs: VecDeque::new(),
                shutdown: false,
            }),
            Condvar::new(),
        ));
        let ready = Arc::new(Mutex::new(VecDeque::new()));
        let n = num_workers.max(1);
        let mut workers = Vec::with_capacity(n);

        for wi in 0..n {
            let r = Arc::clone(&readers);
            let st = Arc::clone(&state);
            let rd = Arc::clone(&ready);
            let h = thread::Builder::new()
                .name(format!("pak-decode-{wi}"))
                .spawn(move || loop {
                    let key = {
                        let (lock, cv) = &*st;
                        let mut guard = lock.lock().unwrap();
                        while guard.jobs.is_empty() && !guard.shutdown {
                            guard = cv.wait(guard).unwrap();
                        }
                        if guard.shutdown && guard.jobs.is_empty() {
                            return;
                        }
                        guard.jobs.pop_front().unwrap()
                    };
                    let t0 = Instant::now();
                    let mut decoded = None;
                    for reader in r.iter() {
                        if let Ok(Some(bytes)) = reader.read_and_decode(key) {
                            decoded = Some(bytes);
                            break;
                        }
                    }
                    let dt = t0.elapsed();
                    rd.lock().unwrap().push_back(DecodedTile {
                        key,
                        bytes: decoded,
                        decode_time: dt,
                    });
                })
                .expect("spawn pak-decode worker");
            workers.push(h);
        }

        Self {
            readers,
            state,
            ready,
            workers,
        }
    }

    /// Non-blocking enqueue of a tile decode request onto background worker threads.
    pub fn request(&self, key: TileKey) {
        let (lock, cv) = &*self.state;
        lock.lock().unwrap().jobs.push_back(key);
        cv.notify_one();
    }

    /// Non-blocking drain of up to `max_tiles` completed tiles (for frame upload budgeting).
    pub fn drain_ready(&self, max_tiles: usize) -> Vec<DecodedTile> {
        let mut guard = self.ready.lock().unwrap();
        let n = max_tiles.min(guard.len());
        let mut out = Vec::with_capacity(n);
        for _ in 0..n {
            if let Some(t) = guard.pop_front() {
                out.push(t);
            }
        }
        out
    }

    /// Decode a batch of tiles across the background worker threads and collect all results.
    pub fn decode_batch_parallel(&self, keys: &[TileKey]) -> Vec<DecodedTile> {
        if keys.is_empty() {
            return Vec::new();
        }
        {
            let (lock, cv) = &*self.state;
            let mut guard = lock.lock().unwrap();
            for &k in keys {
                guard.jobs.push_back(k);
            }
            cv.notify_all();
        }
        let mut out = Vec::with_capacity(keys.len());
        while out.len() < keys.len() {
            let chunk = self.drain_ready(keys.len() - out.len());
            if chunk.is_empty() {
                thread::sleep(Duration::from_micros(50));
            } else {
                out.extend(chunk);
            }
        }
        out
    }

    pub fn readers(&self) -> &[Arc<TilePakReader>] {
        &self.readers
    }
}

impl Drop for PakDecodePool {
    fn drop(&mut self) {
        {
            let (lock, cv) = &*self.state;
            lock.lock().unwrap().shutdown = true;
            cv.notify_all();
        }
        for h in self.workers.drain(..) {
            let _ = h.join();
        }
    }
}

/// Open `.pak` archives from a comma-separated list of file paths and/or directories.
/// Directories are scanned non-recursively for `*.pak` files in sorted order.
pub fn open_paks_from_spec(spec: &str) -> Vec<Arc<TilePakReader>> {
    let mut paths: Vec<PathBuf> = Vec::new();
    for part in spec.split(',').map(str::trim).filter(|s| !s.is_empty()) {
        let p = PathBuf::from(part);
        if p.is_dir() {
            match std::fs::read_dir(&p) {
                Ok(rd) => {
                    let mut dir_paks: Vec<PathBuf> = rd
                        .filter_map(|e| e.ok().map(|e| e.path()))
                        .filter(|p| {
                            p.is_file()
                                && p.extension()
                                    .and_then(|s| s.to_str())
                                    .is_some_and(|e| e.eq_ignore_ascii_case("pak"))
                                && !p
                                    .file_name()
                                    .and_then(|s| s.to_str())
                                    .is_some_and(|n| n.to_ascii_lowercase().starts_with("earth"))
                        })
                        .collect();
                    dir_paks.sort();
                    paths.extend(dir_paks);
                }
                Err(e) => eprintln!("pak: failed to read dir {}: {e}", p.display()),
            }
        } else {
            paths.push(p);
        }
    }
    let mut out = Vec::new();
    for path in paths {
        match TilePakReader::open(&path) {
            Ok(r) => {
                eprintln!(
                    "pak: opened {} ({} entries, {:.2} MB)",
                    path.display(),
                    r.entry_count(),
                    r.file_bytes() as f64 / 1e6
                );
                out.push(Arc::new(r));
            }
            Err(e) => eprintln!("pak: failed to open {}: {e}", path.display()),
        }
    }
    out
}

/// Open comma-separated `.pak` files or directories from `NOVA_TILES_PAK` env var if configured,
/// falling back automatically to `assets/paks` relative to CWD or `current_exe()` ancestor dirs
/// (so launching `target/release/cislunar-ui-preview.exe` from any working directory works).
pub fn open_env_paks() -> Vec<Arc<TilePakReader>> {
    if let Ok(val) = std::env::var("NOVA_TILES_PAK") {
        let normalized = val.replace(';', ",");
        let opened = open_paks_from_spec(&normalized);
        if !opened.is_empty() {
            return opened;
        }
    }
    let mut candidate_dirs: Vec<PathBuf> = vec![PathBuf::from("assets/paks")];
    if let Ok(exe) = std::env::current_exe() {
        let mut cur = exe.parent();
        for _ in 0..4 {
            if let Some(dir) = cur {
                candidate_dirs.push(dir.join("assets").join("paks"));
                cur = dir.parent();
            } else {
                break;
            }
        }
    }
    for dir in candidate_dirs {
        if dir.is_dir() {
            let opened = open_paks_from_spec(&dir.to_string_lossy());
            if !opened.is_empty() {
                return opened;
            }
        }
    }
    Vec::new()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn delta_r16_roundtrip_is_bit_exact_including_wraparound() {
        let dim = HEIGHT_TILE_DIM;
        let mut raw = vec![0u8; dim * dim * 2];
        for y in 0..dim {
            for x in 0..dim {
                // Mix smooth crater slope, wraparound edges (0 / 65535), and high-freq noise.
                let v: u16 = if x == 0 && y == 0 {
                    0
                } else if x == 1 && y == 0 {
                    65535
                } else if x == 2 && y == 0 {
                    0
                } else {
                    let dx = x as f32 - 132.0;
                    let dy = y as f32 - 132.0;
                    let r = (dx * dx + dy * dy).sqrt();
                    let h = 32768.0 + (r * 0.08).sin() * 1400.0 + ((x ^ y) as f32) * 3.0;
                    h.clamp(0.0, 65535.0) as u16
                };
                let idx = (y * dim + x) * 2;
                let le = v.to_le_bytes();
                raw[idx] = le[0];
                raw[idx + 1] = le[1];
            }
        }
        let enc = encode_height_r16_delta(&raw, dim);
        let dec = decode_height_r16_delta(&enc, dim).expect("decode");
        assert_eq!(raw, dec, "delta-R16 decode must be 100% bit-exact");

        let (comp, codec) = compress_tile(TileKind::HeightR16, &raw, 3).expect("compress");
        assert!(comp.len() < raw.len(), "expected compression on smooth terrain");
        let rt = decompress_tile(&comp, raw.len(), codec).expect("decompress");
        assert_eq!(raw, rt, "zstd + delta-R16 round-trip must be 100% bit-exact");
    }

    #[test]
    fn pak_writer_reader_and_worker_pool_roundtrip() {
        let dir = std::env::temp_dir().join(format!("nova_pak_test_{}", std::process::id()));
        let _ = std::fs::create_dir_all(&dir);
        let pak_path = dir.join("test_tiles.pak");

        let mut h_raw = vec![0u8; HEIGHT_TILE_RAW_BYTES];
        for (i, ch) in h_raw.chunks_exact_mut(2).enumerate() {
            let v = ((i * 7 + (i / 264) * 19) & 0xFFFF) as u16;
            let le = v.to_le_bytes();
            ch[0] = le[0];
            ch[1] = le[1];
        }
        let a_raw = vec![0xA5u8; 32768];

        let k_h = TileKey::new(TileKind::HeightR16, 7, 5, 12, 34);
        let k_a = TileKey::new(TileKind::AlbedoBc1, 7, 5, 12, 34);
        let k_miss = TileKey::new(TileKind::HeightR16, 8, 0, 99, 99);

        {
            let mut w = TilePakWriter::create(&pak_path).expect("create pak");
            let (ch, cch) = compress_tile(TileKind::HeightR16, &h_raw, 3).unwrap();
            let (ca, cca) = compress_tile(TileKind::AlbedoBc1, &a_raw, 3).unwrap();
            // Insert out of sorted order to verify writer sorts index cleanly.
            w.write_compressed_entry(k_a, &ca, a_raw.len() as u32, cca).unwrap();
            w.write_compressed_entry(k_h, &ch, h_raw.len() as u32, cch).unwrap();
            let (_, count) = w.finish().unwrap();
            assert_eq!(count, 2);
        }

        let reader = Arc::new(TilePakReader::open(&pak_path).expect("open pak"));
        assert_eq!(reader.entry_count(), 2);
        assert!(reader.find(k_miss).is_none());

        let pool = PakDecodePool::new(vec![reader], 2);
        let batch = pool.decode_batch_parallel(&[k_h, k_a, k_miss]);
        assert_eq!(batch.len(), 3);
        for item in batch {
            if item.key == k_h {
                assert_eq!(item.bytes.as_deref(), Some(h_raw.as_slice()));
            } else if item.key == k_a {
                assert_eq!(item.bytes.as_deref(), Some(a_raw.as_slice()));
            } else {
                assert!(item.bytes.is_none());
            }
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn pak_rejects_corrupt_headers_overflows_and_bad_zstd_without_panicking() {
        let dir = std::env::temp_dir().join("nova_pak_corrupt_test");
        let _ = std::fs::create_dir_all(&dir);

        // 1) index_offset < PAK_HEADER_BYTES
        let p1 = dir.join("bad_index_off.pak");
        let mut hdr = [0u8; PAK_HEADER_BYTES + PAK_INDEX_ENTRY_BYTES];
        hdr[0..4].copy_from_slice(&PAK_MAGIC);
        hdr[4..8].copy_from_slice(&PAK_VERSION.to_le_bytes());
        hdr[8..16].copy_from_slice(&1u64.to_le_bytes());
        hdr[16..24].copy_from_slice(&0u64.to_le_bytes()); // invalid: overlaps header
        std::fs::write(&p1, &hdr).unwrap();
        assert!(TilePakReader::open(&p1).is_err());

        // 2) overflowing entry offset + compressed_len and corrupt zstd payload
        let p2 = dir.join("overflow_entry.pak");
        let mut buf = Vec::new();
        let mut h2 = [0u8; PAK_HEADER_BYTES];
        h2[0..4].copy_from_slice(&PAK_MAGIC);
        h2[4..8].copy_from_slice(&PAK_VERSION.to_le_bytes());
        h2[8..16].copy_from_slice(&2u64.to_le_bytes());
        let idx_off = (PAK_HEADER_BYTES + 8) as u64;
        h2[16..24].copy_from_slice(&idx_off.to_le_bytes());
        buf.extend_from_slice(&h2);
        buf.extend_from_slice(&[0xDE, 0xAD, 0xBE, 0xEF, 0x00, 0x01, 0x02, 0x03]); // corrupt zstd bytes
        let k_ovf = TileKey::new(TileKind::AlbedoBc1, 0, 0, 0, 0);
        let k_zstd = TileKey::new(TileKind::AlbedoBc1, 0, 0, 0, 1);
        let mut ebuf = [0u8; PAK_INDEX_ENTRY_BYTES];
        PakIndexEntry {
            key: k_ovf,
            offset: u64::MAX - 4,
            compressed_len: 16,
            raw_len: 16,
            codec: TileCodec::RawZstd as u32,
        }
        .write_le(&mut ebuf);
        buf.extend_from_slice(&ebuf);
        PakIndexEntry {
            key: k_zstd,
            offset: PAK_HEADER_BYTES as u64,
            compressed_len: 8,
            raw_len: 64,
            codec: TileCodec::RawZstd as u32,
        }
        .write_le(&mut ebuf);
        buf.extend_from_slice(&ebuf);
        std::fs::write(&p2, &buf).unwrap();

        let r = TilePakReader::open(&p2).expect("header is valid");
        assert!(r.read_and_decode(k_ovf).is_err(), "overflowing entry must return Err, not panic");
        assert!(r.read_and_decode(k_zstd).is_err(), "corrupt zstd must return Err, not panic");
        assert!(decompress_tile(&[0u8; 4], MAX_TILE_RAW_BYTES + 1, TileCodec::RawZstd).is_err());

        let _ = std::fs::remove_file(&p1);
        let _ = std::fs::remove_file(&p2);
    }
}
