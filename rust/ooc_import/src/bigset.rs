//! Point sets larger than memory, for the out-of-core append.
//!
//! A [`Big`] is a point set held partly in memory and partly in a temporary
//! file of records — 16 bytes of point followed by the attribute record, the
//! layout of the streaming build's spill files. A [`Bucket`] collects points
//! into one: in memory while they stay below a limit, then in chunks written
//! sequentially to its file. Points are addressed by a global index — the
//! memory part first, then the file in order — so a uniform sample can be
//! drawn over the whole set and taken out in one sequential pass.
//!
//! Points can also be taken out by index without rewriting the file (they
//! are read by random access and skipped from then on), and every set knows
//! a bounding box of its points: a set lying in one octant of a node can
//! give the node its sample and go down whole, at no cost in I/O.
//!
//! Temporary files live in a [`SpillDir`] next to the output (the same
//! volume as the result), removed when it is dropped, whatever happened.

use crate::ctx::{Ctx, Result};
use crate::format::{Point3f, PointSet};
use std::fs::File;
use std::io::{BufReader, BufWriter, Read, Write};
use crate::reader::read_at;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

/// A directory of temporary files, deleted with everything in it on drop.
pub struct SpillDir {
    path: PathBuf,
    next: AtomicU64,
    created: std::sync::Mutex<bool>,
}

impl SpillDir {
    pub fn new(path: PathBuf) -> SpillDir {
        SpillDir { path, next: AtomicU64::new(0), created: std::sync::Mutex::new(false) }
    }

    fn file(&self) -> Result<PathBuf> {
        {
            let mut c = self.created.lock().unwrap_or_else(|e| e.into_inner());
            if !*c {
                std::fs::create_dir_all(&self.path)
                    .map_err(|e| format!("Cannot create the temporary folder {}: {e}", self.path.display()))?;
                *c = true;
            }
        }
        let n = self.next.fetch_add(1, Ordering::Relaxed);
        Ok(self.path.join(format!("{n:08}.pts")))
    }
}

impl Drop for SpillDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.path);
    }
}

fn io_err(path: &Path, what: &str, e: std::io::Error) -> String {
    format!("I/O error {what} temporary file {}: {e}", path.display())
}

/// The part of a [`Big`] on disk. The file is deleted when this is dropped.
pub struct Spilled {
    path: PathBuf,
    /// Records in the file.
    n: u64,
    stride: usize,
    /// Records taken out (sorted file positions): skipped when reading.
    skip: Vec<u64>,
}

impl Spilled {
    fn live(&self) -> u64 {
        self.n - self.skip.len() as u64
    }
}

/// An empty box, grown by `grow`.
pub const NO_BOX: ([f32; 3], [f32; 3]) = ([f32::INFINITY; 3], [f32::NEG_INFINITY; 3]);

#[inline]
pub fn grow(b: &mut ([f32; 3], [f32; 3]), p: &Point3f) {
    let v = [p.x, p.y, p.z];
    for k in 0..3 {
        b.0[k] = b.0[k].min(v[k]);
        b.1[k] = b.1[k].max(v[k]);
    }
}

fn box_of(ps: &PointSet) -> ([f32; 3], [f32; 3]) {
    let mut b = NO_BOX;
    for p in &ps.xyz {
        grow(&mut b, p);
    }
    b
}

fn union(a: ([f32; 3], [f32; 3]), b: ([f32; 3], [f32; 3])) -> ([f32; 3], [f32; 3]) {
    let mut o = a;
    for k in 0..3 {
        o.0[k] = o.0[k].min(b.0[k]);
        o.1[k] = o.1[k].max(b.1[k]);
    }
    o
}

impl Drop for Spilled {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.path);
    }
}

/// A point set in memory and (optionally) on disk.
pub struct Big {
    pub mem: PointSet,
    disk: Option<Spilled>,
    /// Contains every point (it may be larger after points are taken out).
    bbox: ([f32; 3], [f32; 3]),
}

impl Big {
    pub fn from_mem(mem: PointSet) -> Big {
        let bbox = box_of(&mem);
        Big { mem, disk: None, bbox }
    }

    pub fn bbox(&self) -> ([f32; 3], [f32; 3]) {
        self.bbox
    }

    pub fn len(&self) -> u64 {
        self.mem.len() as u64 + self.disk.as_ref().map_or(0, |d| d.live())
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    pub fn on_disk(&self) -> u64 {
        self.disk.as_ref().map_or(0, |d| d.live())
    }

    /// `ps` joins the memory part (in front).
    pub fn prepend(mut self, mut ps: PointSet) -> Big {
        self.bbox = union(self.bbox, box_of(&ps));
        ps.extend(std::mem::take(&mut self.mem));
        self.mem = ps;
        self
    }

    /// Takes out the points at the given global indices (sorted, distinct):
    /// those in memory directly, those on disk by random access — the file
    /// is not rewritten, its records are skipped from then on.
    pub fn take(&mut self, sel: &[i64]) -> Result<PointSet> {
        let stride = self.mem.stride as usize;
        let mut out = PointSet::with_stride(stride as u32);
        out.reserve(sel.len());
        let nm = self.mem.len();
        let split = sel.partition_point(|&g| (g as usize) < nm);
        if split > 0 {
            let mut keep = PointSet::with_stride(stride as u32);
            keep.reserve(nm - split);
            let mut j = 0;
            for i in 0..nm {
                if j < split && sel[j] as usize == i {
                    out.append_from(&self.mem, i);
                    j += 1;
                } else {
                    keep.append_from(&self.mem, i);
                }
            }
            self.mem = keep;
        }
        if split == sel.len() {
            return Ok(out);
        }
        let d = self.disk.as_mut().ok_or("Point index past the end of a set")?;
        // Live position e → file position: the e-th record not skipped.
        let mut raw = Vec::with_capacity(sel.len() - split);
        let mut si = 0usize;
        for &g in &sel[split..] {
            let e = g as u64 - nm as u64;
            let mut r = e + si as u64;
            while si < d.skip.len() && d.skip[si] <= r {
                si += 1;
                r = e + si as u64;
            }
            if r >= d.n {
                return Err("Point index past the end of a set".into());
            }
            raw.push(r);
        }
        let rec = 16 + d.stride;
        let f = File::open(&d.path).map_err(|e| io_err(&d.path, "opening", e))?;
        let mut buf = vec![0u8; rec];
        for &r in &raw {
            read_at(&f, &mut buf, r * rec as u64).map_err(|e| io_err(&d.path, "reading", e))?;
            out.push(Point3f::from_bytes(&buf[..16]), &buf[16..]);
        }
        let mut merged = Vec::with_capacity(d.skip.len() + raw.len());
        let (mut a, mut b) = (0, 0);
        while a < d.skip.len() || b < raw.len() {
            if b == raw.len() || (a < d.skip.len() && d.skip[a] < raw[b]) {
                merged.push(d.skip[a]);
                a += 1;
            } else {
                merged.push(raw[b]);
                b += 1;
            }
        }
        d.skip = merged;
        Ok(out)
    }

    /// Everything in memory; the file is read once and deleted.
    pub fn load(self) -> Result<PointSet> {
        let Big { mut mem, disk, .. } = self;
        let Some(d) = disk else { return Ok(mem) };
        let stride = d.stride;
        let rec = 16 + stride;
        mem.xyz.try_reserve_exact(d.live() as usize).map_err(|_| "Out of memory while loading points".to_string())?;
        mem.attr
            .try_reserve_exact(d.live() as usize * stride)
            .map_err(|_| "Out of memory while loading points".to_string())?;
        let mut si = 0usize;
        let mut pos = 0u64;
        let f = File::open(&d.path).map_err(|e| io_err(&d.path, "opening", e))?;
        let mut r = BufReader::with_capacity(1 << 22, f);
        let mut buf = vec![0u8; (1 << 14) * rec];
        let mut left = d.n as usize;
        while left > 0 {
            let take = left.min(1 << 14);
            let b = &mut buf[..take * rec];
            r.read_exact(b).map_err(|e| io_err(&d.path, "reading", e))?;
            for c in b.chunks_exact(rec) {
                if si < d.skip.len() && d.skip[si] == pos {
                    si += 1;
                } else {
                    mem.xyz.push(Point3f::from_bytes(&c[..16]));
                    mem.attr.extend_from_slice(&c[16..]);
                }
                pos += 1;
            }
            left -= take;
        }
        Ok(mem)
    }

    /// f(global index, point, attribute record) for every point, the memory
    /// part first; the file is read sequentially and deleted afterwards.
    pub fn drain(self, ctx: &Ctx, mut f: impl FnMut(u64, &Point3f, &[u8]) -> Result<()>) -> Result<()> {
        let Big { mem, disk, .. } = self;
        let s = mem.stride as usize;
        for i in 0..mem.len() {
            f(i as u64, &mem.xyz[i], &mem.attr[i * s..(i + 1) * s])?;
        }
        let base = mem.len() as u64;
        drop(mem);
        let Some(d) = disk else { return Ok(()) };
        let rec = 16 + d.stride;
        let file = File::open(&d.path).map_err(|e| io_err(&d.path, "opening", e))?;
        let mut r = BufReader::with_capacity(1 << 22, file);
        let mut buf = vec![0u8; (1 << 14) * rec];
        let (mut pos, mut live, mut si) = (0u64, 0u64, 0usize);
        while pos < d.n {
            ctx.check_cancel()?;
            let take = (d.n - pos).min(1 << 14) as usize;
            let b = &mut buf[..take * rec];
            r.read_exact(b).map_err(|e| io_err(&d.path, "reading", e))?;
            for c in b.chunks_exact(rec) {
                if si < d.skip.len() && d.skip[si] == pos {
                    si += 1;
                } else {
                    f(base + live, &Point3f::from_bytes(&c[..16]), &c[16..])?;
                    live += 1;
                }
                pos += 1;
            }
        }
        Ok(())
    }
}

/// Collects points into a [`Big`]: in memory up to `keep` bytes, then in
/// chunks of `chunk` bytes appended to a file of `dir`.
pub struct Bucket<'d> {
    pub mem: PointSet,
    dir: &'d SpillDir,
    keep: usize,
    chunk: usize,
    file: Option<(PathBuf, BufWriter<File>)>,
    n_disk: u64,
    raw: Vec<u8>,
    /// Box of the points written to the file.
    disk_box: ([f32; 3], [f32; 3]),
}

impl<'d> Bucket<'d> {
    pub fn new(stride: u32, dir: &'d SpillDir, keep: usize, chunk: usize) -> Bucket<'d> {
        Bucket { mem: PointSet::with_stride(stride), dir, keep, chunk: chunk.max(1), file: None, n_disk: 0, raw: Vec::new(), disk_box: NO_BOX }
    }

    fn mem_bytes(&self) -> usize {
        self.mem.len() * (16 + self.mem.stride as usize)
    }

    pub fn len(&self) -> u64 {
        self.mem.len() as u64 + self.n_disk
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    #[inline]
    pub fn push(&mut self, p: &Point3f, attr: &[u8]) -> Result<()> {
        self.mem.push(*p, attr);
        if self.mem.len() & 1023 == 0 {
            self.spill_if_full()?;
        }
        Ok(())
    }

    /// Writes the memory part out once it is over the limit (the `keep`
    /// limit until the bucket first spills, `chunk` afterwards).
    pub fn spill_if_full(&mut self) -> Result<()> {
        let limit = if self.file.is_some() { self.chunk } else { self.keep };
        if self.mem_bytes() > limit {
            self.write_mem()?;
        }
        Ok(())
    }

    fn write_mem(&mut self) -> Result<()> {
        if self.mem.is_empty() {
            return Ok(());
        }
        if self.file.is_none() {
            let path = self.dir.file()?;
            let f = File::create(&path).map_err(|e| io_err(&path, "creating", e))?;
            self.file = Some((path, BufWriter::with_capacity(1 << 22, f)));
        }
        let s = self.mem.stride as usize;
        let rec = 16 + s;
        self.raw.clear();
        self.raw.reserve(self.mem.len() * rec);
        for i in 0..self.mem.len() {
            grow(&mut self.disk_box, &self.mem.xyz[i]);
            self.raw.extend_from_slice(&self.mem.xyz[i].to_bytes());
            self.raw.extend_from_slice(&self.mem.attr[i * s..(i + 1) * s]);
        }
        let (path, w) = self.file.as_mut().ok_or("spill file missing")?;
        w.write_all(&self.raw).map_err(|e| io_err(path, "writing", e))?;
        self.n_disk += self.mem.len() as u64;
        self.mem.xyz.clear();
        self.mem.attr.clear();
        Ok(())
    }

    /// The points collected. A bucket that spilled writes out its memory
    /// part too, so what stays in memory is bounded by `keep`.
    pub fn finish(mut self) -> Result<Big> {
        if self.file.is_some() {
            self.write_mem()?;
        }
        let stride = self.mem.stride as usize;
        let disk = match self.file.take() {
            Some((path, mut w)) => {
                w.flush().map_err(|e| io_err(&path, "writing", e))?;
                drop(w);
                Some(Spilled { path, n: self.n_disk, stride, skip: Vec::new() })
            }
            None => None,
        };
        let mem = std::mem::take(&mut self.mem);
        let bbox = union(self.disk_box, box_of(&mem));
        Ok(Big { mem, disk, bbox })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bucket_round_trip_and_drain_order() {
        let dir = std::env::temp_dir().join(format!("ooc-bigset-test-{}", std::process::id()));
        {
            let sd = SpillDir::new(dir.clone());
            let ctx = Ctx::default();
            let mut b = Bucket::new(8, &sd, 64 * 24, 32 * 24);
            for i in 0..10_000u64 {
                let p = Point3f { x: i as f32, ..Default::default() };
                b.push(&p, &i.to_le_bytes()).unwrap();
            }
            let big = b.finish().unwrap();
            assert_eq!(big.len(), 10_000);
            assert!(big.on_disk() > 9_000);
            let mut seen = Vec::new();
            big.drain(&ctx, |g, p, a| {
                assert_eq!(p.x as u64, u64::from_le_bytes(a.try_into().unwrap()));
                seen.push((g, p.x as u64));
                Ok(())
            })
            .unwrap();
            assert!(seen.iter().enumerate().all(|(i, &(g, _))| g == i as u64));
            let mut v: Vec<u64> = seen.iter().map(|s| s.1).collect();
            v.sort();
            assert_eq!(v, (0..10_000).collect::<Vec<_>>());

            let mut b = Bucket::new(8, &sd, 64 * 24, 32 * 24);
            for i in 0..5_000u64 {
                b.push(&Point3f { x: i as f32, ..Default::default() }, &i.to_le_bytes()).unwrap();
            }
            let ps = b.finish().unwrap().prepend(PointSet::with_stride(8)).load().unwrap();
            assert_eq!(ps.len(), 5_000);
            assert!(ps.is_consistent());

            // Taking points out by index, twice, then reading the rest.
            let mut b = Bucket::new(8, &sd, 64 * 24, 32 * 24);
            for i in 0..3_000u64 {
                b.push(&Point3f { x: i as f32, ..Default::default() }, &i.to_le_bytes()).unwrap();
            }
            let mut big = b.finish().unwrap().prepend({
                let mut m = PointSet::with_stride(8);
                for i in 3_000..3_100u64 {
                    m.push(Point3f { x: i as f32, ..Default::default() }, &i.to_le_bytes());
                }
                m
            });
            assert_eq!(big.bbox(), ([0.0, 0.0, 0.0], [3099.0, 0.0, 0.0]));
            let t1 = big.take(&[0, 5, 99, 100, 101, 2000, 3099]).unwrap();
            let t2 = big.take(&[0, 100, 100 + 1000, 3092]).unwrap();
            assert_eq!(big.len(), 3_100 - 11);
            let mut got: Vec<u64> = t1.attr.chunks(8).chain(t2.attr.chunks(8)).map(|c| u64::from_le_bytes(c.try_into().unwrap())).collect();
            let mut rest = Vec::new();
            let mut last = None;
            big.drain(&ctx, |g, p, a| {
                assert_eq!(Some(g), last.map(|l: u64| l + 1).or(Some(0)));
                last = Some(g);
                let v = u64::from_le_bytes(a.try_into().unwrap());
                assert_eq!(p.x as u64, v);
                rest.push(v);
                Ok(())
            })
            .unwrap();
            got.extend(&rest);
            got.sort();
            assert_eq!(got, (0..3_100).collect::<Vec<_>>());
        }
        assert!(!dir.exists(), "the spill folder is removed");
    }
}
