//! Small I/O building blocks shared by the readers and the builders.

use std::fs::File;
use std::io::{self, Read, Seek, SeekFrom};
use std::sync::mpsc::{sync_channel, Receiver, SyncSender};
use std::thread::JoinHandle;

/// Reads `want` bytes or up to EOF, whichever comes first.
pub fn read_up_to(f: &mut impl Read, buf: &mut [u8]) -> io::Result<usize> {
    let mut got = 0;
    while got < buf.len() {
        match f.read(&mut buf[got..]) {
            Ok(0) => break,
            Ok(n) => got += n,
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(e) => return Err(e),
        }
    }
    Ok(got)
}

/// Reads a byte range of a file into a new vector (shorter at EOF).
pub fn read_range(f: &mut File, offset: u64, len: u64) -> io::Result<Vec<u8>> {
    f.seek(SeekFrom::Start(offset))?;
    let mut v = Vec::new();
    f.take(len).read_to_end(&mut v)?;
    Ok(v)
}

// ── ReadAhead ────────────────────────────────────────────────────────────────
//   A background thread that reads the next chunk of a record stream while the
//   caller decodes the current one, so disk and CPU overlap instead of
//   alternating. Chunks always hold whole records; buffers are recycled, so
//   the memory held is a fixed handful of chunks whatever the file size.

pub struct ReadAhead {
    rx: Option<Receiver<io::Result<Vec<u8>>>>,
    recycle: Option<SyncSender<Vec<u8>>>,
    handle: Option<JoinHandle<()>>,
}

impl ReadAhead {
    /// Streams `total_records` records of `record_len` bytes starting at
    /// `start`, `chunk_records` per chunk. Stops early at EOF.
    pub fn new(
        mut file: File,
        start: u64,
        total_records: u64,
        record_len: usize,
        chunk_records: usize,
    ) -> io::Result<Self> {
        file.seek(SeekFrom::Start(start))?;
        let (tx, rx) = sync_channel::<io::Result<Vec<u8>>>(1);
        let (recycle_tx, recycle_rx) = sync_channel::<Vec<u8>>(4);
        let handle = std::thread::Builder::new()
            .name("ooc-read-ahead".into())
            .spawn(move || {
                let mut remaining = total_records;
                while remaining > 0 && record_len > 0 {
                    let want = remaining.min(chunk_records as u64) as usize;
                    let mut buf = recycle_rx.try_recv().unwrap_or_default();
                    buf.resize(want * record_len, 0);
                    let got = match read_up_to(&mut file, &mut buf) {
                        Ok(n) => n,
                        Err(e) => {
                            let _ = tx.send(Err(e));
                            return;
                        }
                    };
                    let whole = got / record_len;
                    buf.truncate(whole * record_len);
                    let short = whole < want;
                    remaining -= whole as u64;
                    if whole > 0 && tx.send(Ok(buf)).is_err() {
                        return; // consumer went away
                    }
                    if short {
                        return; // EOF
                    }
                }
            })?;
        Ok(ReadAhead { rx: Some(rx), recycle: Some(recycle_tx), handle: Some(handle) })
    }

    /// Next chunk, or None at the end of the stream.
    pub fn next_chunk(&mut self) -> Option<io::Result<Vec<u8>>> {
        if let Some(c) = self.rx.as_ref().and_then(|rx| rx.recv().ok()) {
            return Some(c);
        }
        // Channel closed: the stream ended — or the thread died, which must
        // not pass for a short file.
        if let Some(h) = self.handle.take() {
            if h.join().is_err() {
                return Some(Err(io::Error::other("read-ahead thread panicked")));
            }
        }
        None
    }

    /// Hands a consumed buffer back for reuse.
    pub fn give_back(&self, buf: Vec<u8>) {
        if let Some(r) = &self.recycle {
            let _ = r.try_send(buf);
        }
    }
}

impl Drop for ReadAhead {
    fn drop(&mut self) {
        // Closing both channels unblocks the thread wherever it is waiting.
        self.rx.take();
        self.recycle.take();
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

// ── Little-endian field access with bounds checks ────────────────────────────

pub fn le_u16(b: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([b[at], b[at + 1]])
}
pub fn le_u32(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}
pub fn le_i32(b: &[u8], at: usize) -> i32 {
    i32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}
pub fn le_u64(b: &[u8], at: usize) -> u64 {
    let mut a = [0u8; 8];
    a.copy_from_slice(&b[at..at + 8]);
    u64::from_le_bytes(a)
}
pub fn le_f64(b: &[u8], at: usize) -> f64 {
    f64::from_bits(le_u64(b, at))
}
