//! Temporary "spill" files of the streaming build: an asynchronous writer and
//! a router that sorts a batch of records by destination file.

use crate::ctx::Result;
use crate::format::Point3f;
use crate::io::ReadAhead;
use rayon::prelude::*;
use std::fs::File;
use std::io::{Read, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{sync_channel, Receiver, SyncSender};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;

/// Errors worth retrying: the file system (typically a network or cloud-sync
/// folder — OneDrive, iCloud Drive, SMB) did not answer in time, or the call
/// was interrupted. Anything else (disk full, permissions) fails at once.
pub fn is_transient(e: &std::io::Error) -> bool {
    use std::io::ErrorKind::*;
    if matches!(e.kind(), TimedOut | Interrupted | WouldBlock) {
        return true;
    }
    match e.raw_os_error() {
        Some(60) => cfg!(target_os = "macos"),                       // ETIMEDOUT
        Some(110) => cfg!(target_os = "linux"),                      // ETIMEDOUT
        Some(121) | Some(1460) | Some(10060) => cfg!(windows),       // semaphore / wait / socket timeout
        _ => false,
    }
}

const RETRY_ATTEMPTS: u32 = 6;

/// Runs `op`, repeating it with a growing pause (0.25 s … 8 s, ~15 s in all)
/// while it fails with a transient error.
pub fn retry_io<T>(mut op: impl FnMut() -> std::io::Result<T>) -> std::io::Result<T> {
    let mut attempt = 0;
    loop {
        match op() {
            Err(e) if is_transient(&e) && attempt < RETRY_ATTEMPTS => {
                std::thread::sleep(std::time::Duration::from_millis(250u64 << attempt));
                attempt += 1;
            }
            r => return r,
        }
    }
}

/// `write_all` that keeps its place across transient errors instead of
/// restarting (and so duplicating) a partly written run.
fn write_all_retry(f: &mut File, mut data: &[u8]) -> std::io::Result<()> {
    let mut attempt = 0;
    while !data.is_empty() {
        match f.write(data) {
            Ok(0) => return Err(std::io::Error::new(std::io::ErrorKind::WriteZero, "failed to write the temporary file")),
            Ok(n) => {
                data = &data[n..];
                attempt = 0;
            }
            Err(e) if is_transient(&e) && attempt < RETRY_ATTEMPTS => {
                std::thread::sleep(std::time::Duration::from_millis(250u64 << attempt));
                attempt += 1;
            }
            Err(e) => return Err(e),
        }
    }
    Ok(())
}

#[derive(Clone, Copy, Debug)]
pub struct Run {
    pub file: u32,
    pub offset: usize,
    pub bytes: usize,
}

struct Job {
    buf: Vec<u8>,
    runs: Vec<Run>,
}

/// Appends batches to a fixed set of files from a background thread. Two
/// buffers circulate — the one being filled and the one being written — and
/// each file is created on its first write, so hundreds of mostly-empty
/// targets cost neither handles nor empty files.
pub struct SpillWriter {
    tx: Option<SyncSender<Job>>,
    recycled: Receiver<Vec<u8>>,
    handle: Option<JoinHandle<()>>,
    failed: Arc<AtomicBool>,
    error: Arc<Mutex<Option<String>>>,
}

impl SpillWriter {
    pub fn open(paths: Vec<PathBuf>) -> Result<SpillWriter> {
        let (tx, rx) = sync_channel::<Job>(0);
        let (back_tx, back_rx) = sync_channel::<Vec<u8>>(2);
        let failed = Arc::new(AtomicBool::new(false));
        let f2 = failed.clone();
        let error: Arc<Mutex<Option<String>>> = Arc::new(Mutex::new(None));
        let e2 = error.clone();
        let handle = std::thread::Builder::new()
            .name("ooc-spill-writer".into())
            .spawn(move || {
                let mut files: Vec<Option<File>> = (0..paths.len()).map(|_| None).collect();
                while let Ok(job) = rx.recv() {
                    if !f2.load(Ordering::Relaxed) {
                        for r in &job.runs {
                            let idx = r.file as usize;
                            let ok = (|| -> std::io::Result<()> {
                                let slot = files.get_mut(idx).ok_or_else(|| {
                                    std::io::Error::other("spill file index out of range")
                                })?;
                                if slot.is_none() {
                                    *slot = Some(retry_io(|| File::create(&paths[idx]))?);
                                }
                                let data = job
                                    .buf
                                    .get(r.offset..r.offset + r.bytes)
                                    .ok_or_else(|| std::io::Error::other("spill run out of range"))?;
                                match slot.as_mut() {
                                    Some(f) => write_all_retry(f, data),
                                    None => Ok(()),
                                }
                            })();
                            if let Err(e) = ok {
                                if let Ok(mut g) = e2.lock() {
                                    g.get_or_insert_with(|| {
                                        format!("{}: {e}", paths.get(idx).map(|p| p.display().to_string()).unwrap_or_default())
                                    });
                                }
                                f2.store(true, Ordering::Relaxed);
                                break;
                            }
                        }
                    }
                    let _ = back_tx.try_send(job.buf);
                }
                // Temporary files: written with unbuffered write_all, so every
                // error has already surfaced; no fsync (they never outlive the build).
                drop(files);
            })
            .map_err(|e| format!("Cannot start the spill writer: {e}"))?;
        Ok(SpillWriter { tx: Some(tx), recycled: back_rx, handle: Some(handle), failed, error })
    }

    /// Queues `buf`'s runs; returns, in `buf`, a drained buffer for reuse.
    /// Blocks while the previous batch is still being written.
    pub fn submit(&mut self, buf: &mut Vec<u8>, runs: &mut Vec<Run>) {
        let job = Job { buf: std::mem::take(buf), runs: std::mem::take(runs) };
        if let Some(tx) = &self.tx {
            if tx.send(job).is_err() {
                self.failed.store(true, Ordering::Relaxed);
            }
        }
        if let Ok(b) = self.recycled.try_recv() {
            *buf = b;
        }
    }

    pub fn failed(&self) -> bool {
        self.failed.load(Ordering::Relaxed)
    }

    /// What went wrong, once `failed()`: the file and the operating system's message.
    pub fn error(&self) -> String {
        self.error.lock().ok().and_then(|g| g.clone()).unwrap_or_else(|| "unknown error".into())
    }

    /// Waits for the last batch and closes every file. False on any I/O error.
    pub fn finish(&mut self) -> bool {
        self.tx.take();
        if let Some(h) = self.handle.take() {
            if h.join().is_err() {
                self.failed.store(true, Ordering::Relaxed);
            }
        }
        !self.failed()
    }
}

impl Drop for SpillWriter {
    fn drop(&mut self) {
        self.finish();
    }
}

/// Sorts a batch of records by destination slot and hands it to a writer.
/// Records keep their input order within each slot. The scatter is split by
/// slot ranges: every worker scans all keys but writes only its own,
/// contiguous range of the output buffer.
pub struct RecordRouter {
    slots: usize,
    threads: usize,
    keys: Vec<i32>,
    buf: Vec<u8>,
    runs: Vec<Run>,
}

impl RecordRouter {
    pub fn new(slots: usize, threads: usize) -> Self {
        RecordRouter { slots, threads: threads.max(1), keys: Vec::new(), buf: Vec::new(), runs: Vec::new() }
    }

    pub fn route<K, C>(
        &mut self,
        n: usize,
        rec_len: usize,
        out: &mut SpillWriter,
        key_of: K,
        copy_rec: C,
        slot_counts: &mut [i64],
    ) where
        K: Fn(usize) -> i32 + Sync,
        C: Fn(&mut [u8], usize) + Sync,
    {
        const BLOCK: usize = 1 << 15;
        self.keys.resize(n, -1);
        self.keys.par_chunks_mut(BLOCK).enumerate().for_each(|(b, ks)| {
            for (j, k) in ks.iter_mut().enumerate() {
                *k = key_of(b * BLOCK + j);
            }
        });

        let mut cnt = vec![0usize; self.slots];
        for &k in &self.keys {
            if k >= 0 {
                cnt[k as usize] += 1;
            }
        }
        let mut start = vec![0usize; self.slots + 1];
        for s in 0..self.slots {
            start[s + 1] = start[s] + cnt[s];
            slot_counts[s] += cnt[s] as i64;
        }
        let total = start[self.slots];
        self.buf.resize(total * rec_len, 0);

        // Contiguous slot groups of roughly equal record counts.
        let groups = self.threads.min(self.slots.max(1));
        let mut bounds = vec![0usize];
        let mut acc = 0usize;
        for (s, &c) in cnt.iter().enumerate() {
            acc += c;
            let g = bounds.len();
            if g < groups && acc * groups >= total * g && s + 1 < self.slots {
                bounds.push(s + 1);
            }
        }
        bounds.push(self.slots);

        let mut parts: Vec<(usize, usize, &mut [u8])> = Vec::with_capacity(bounds.len());
        let mut rest: &mut [u8] = &mut self.buf[..total * rec_len];
        for w in bounds.windows(2) {
            let (lo, hi) = (w[0], w[1]);
            let bytes = (start[hi] - start[lo]) * rec_len;
            let (head, tail) = std::mem::take(&mut rest).split_at_mut(bytes);
            rest = tail;
            parts.push((lo, hi, head));
        }
        let keys = &self.keys;
        let start_ref = &start;
        parts.into_par_iter().for_each(|(lo, hi, dst)| {
            if dst.is_empty() {
                return;
            }
            let base = start_ref[lo];
            let mut cursor: Vec<usize> = start_ref[lo..hi].to_vec();
            for (i, &k) in keys.iter().enumerate() {
                if k < 0 {
                    continue;
                }
                let k = k as usize;
                if k < lo || k >= hi {
                    continue;
                }
                let p = cursor[k - lo];
                cursor[k - lo] = p + 1;
                let at = (p - base) * rec_len;
                copy_rec(&mut dst[at..at + rec_len], i);
            }
        });

        self.runs.clear();
        for s in 0..self.slots {
            if cnt[s] > 0 {
                self.runs.push(Run { file: s as u32, offset: start[s] * rec_len, bytes: cnt[s] * rec_len });
            }
        }
        out.submit(&mut self.buf, &mut self.runs);
    }
}

/// Point decoder for compact spill records (attribute record → Point3f).
pub type DecodeFn<'a> = &'a (dyn Fn(&[u8]) -> Point3f + Sync);

/// Streams a spill file chunk by chunk: fn(records, points, n). Points are
/// decoded in parallel when the records do not carry them.
pub fn for_each_spill_chunk(
    path: &Path,
    count: i64,
    stride: usize,
    rec_len: usize,
    decode: Option<DecodeFn<'_>>,
    mut f: impl FnMut(&[u8], &[Point3f]),
) -> Result<()> {
    if count == 0 {
        return Ok(());
    }
    let compact = stride != 0 && decode.is_some();
    let file = retry_io(|| File::open(path)).map_err(|e| format!("Cannot open temporary file {}: {e}", path.display()))?;
    let mut ra = ReadAhead::new(file, 0, count as u64, rec_len, 1 << 18)
        .map_err(|e| format!("I/O error reading a temporary file: {e}"))?;
    let mut pts: Vec<Point3f> = Vec::new();
    let mut done: i64 = 0;
    while let Some(chunk) = ra.next_chunk() {
        let raw = chunk.map_err(|e| format!("I/O error reading a temporary file: {e}"))?;
        let got = raw.len() / rec_len;
        pts.resize(got, Point3f::default());
        pts.par_iter_mut().zip(raw.par_chunks_exact(rec_len)).for_each(|(o, r)| {
            *o = match (compact, decode) {
                (true, Some(d)) => d(r),
                _ => Point3f::from_bytes(&r[..16]),
            }
        });
        f(&raw, &pts);
        done += got as i64;
        ra.give_back(raw);
    }
    if done != count {
        return Err(format!(
            "Temporary file {} holds {} records, expected {}",
            path.display(),
            done,
            count
        ));
    }
    Ok(())
}

/// Reads a spill file back into memory and deletes it.
pub fn load_spill(path: &Path, attr_stride: usize, decode: Option<DecodeFn<'_>>) -> Result<crate::format::PointSet> {
    use crate::format::PointSet;
    let compact = attr_stride != 0 && decode.is_some();
    let rec_len = if compact { 0 } else { 16 } + attr_stride;
    let io_err = |e: std::io::Error| format!("Cannot read temporary file {}: {e}", path.display());
    let mut out = PointSet::with_stride(attr_stride as u32);

    if !path.exists() {
        return Ok(out); // a piece nothing was routed to
    }
    let len = retry_io(|| std::fs::metadata(path)).map_err(io_err)?.len() as usize;
    if rec_len == 0 || !len.is_multiple_of(rec_len) {
        return Err(format!("Temporary file {} has a partial record", path.display()));
    }
    let n = len / rec_len;

    if compact {
        // The file IS the attribute array; points are rebuilt from it.
        out.attr = retry_io(|| std::fs::read(path)).map_err(io_err)?;
        let d = decode.ok_or("decoder missing")?;
        out.xyz = vec![Point3f::default(); n];
        out.xyz
            .par_iter_mut()
            .zip(out.attr.par_chunks_exact(attr_stride))
            .for_each(|(o, r)| *o = d(r));
    } else {
        // In blocks: a whole-file raw buffer would be a second copy of the piece.
        out.xyz.reserve_exact(n);
        out.attr.reserve_exact(n * attr_stride);
        let mut f = retry_io(|| File::open(path)).map_err(io_err)?;
        let mut raw = vec![0u8; (1 << 16) * rec_len];
        let mut done = 0usize;
        while done < n {
            let take = (n - done).min(1 << 16);
            let buf = &mut raw[..take * rec_len];
            f.read_exact(buf).map_err(io_err)?;
            for r in buf.chunks_exact(rec_len) {
                out.xyz.push(Point3f::from_bytes(&r[..16]));
                if attr_stride != 0 {
                    out.attr.extend_from_slice(&r[16..]);
                }
            }
            done += take;
        }
    }
    std::fs::remove_file(path).ok();
    Ok(out)
}
