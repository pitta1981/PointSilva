//! Removing the obsolete data an update leaves in an OOC1 file.
//!
//! Every byte of an OOC1 file past the header and node table is found through
//! an absolute offset: node point payloads, node attribute blocks, the
//! attribute table, the blobs and the blob directory. Whatever no offset
//! points at is obsolete — typically the old payload of a node that an append
//! rewrote: the tree references its new version only.
//!
//! Compaction gives that space back without rewriting the file. A frontier
//! is chosen; the pieces before it stay where they are, the pieces after it
//! move — into the gaps before it where they fit (largest first, best fit),
//! and the others slide down to sit right after it — and the file ends
//! after the last of them. A frontier far back moves little and leaves the
//! gaps no tail piece fits; one further forward closes more gaps but moves
//! more. The frontier is chosen among candidates whose cost stays in
//! proportion to the obsolete bytes, so the work is bounded by those, not by
//! the size of the file.
//!
//! Gaps too small for anything are what is left (reported).
//!
//! The same planner lays out freshly written files (writer.rs): the node
//! table is reserved for an upper bound on the node count, and the slack the
//! real count leaves is filled with payloads from the end of the file. And
//! `check_layout` accounts for every byte of a finished file — the
//! verification every write ends with.
//!
//! Alignment: 8 bytes, what the readers need (Point3f is read in place as
//! floats, attribute records may start with doubles, the tables and the blob
//! directory hold u64). Pieces whose length is not a multiple of 8 (a LAS
//! attribute block, a blob) are followed by up to 7 bytes of padding — the
//! only unused bytes a compact file has.

use crate::ctx::{Ctx, Result};
use crate::format::*;
use crate::reader::{read_at, OocFile};
use crate::writer::write_at;
use rayon::prelude::*;
use std::collections::BTreeSet;
use std::fs::{File, OpenOptions};
use std::path::{Path, PathBuf};

pub const ALIGN: u64 = 8;

pub fn align(v: u64) -> u64 {
    (v + ALIGN - 1) & !(ALIGN - 1)
}

/// One contiguous piece of the file. `src` is where it is now, None for data
/// not written yet (index tables, blobs). Pieces below the reserved head of
/// the file (header + node table + its slack) are moved too.
#[derive(Clone, Copy, Debug)]
pub struct Piece {
    pub src: Option<u64>,
    pub len: u64,
}

#[derive(Debug, Default)]
pub struct Plan {
    pub reserved: u64,
    /// The frontier: pieces placed below it filled a gap, pieces of the tail
    /// placed at or past it slid down.
    pub keep_end: u64,
    /// Destination of every piece (its `src` when it stays; 0 when empty).
    pub dst: Vec<u64>,
    /// End of the file.
    pub end: u64,
    /// Gaps left below `end` that nothing fits in.
    pub gaps: Vec<(u64, u64)>,
    /// Bytes copied to a new place.
    pub moved: u64,
}

impl Plan {
    pub fn gap_bytes(&self) -> u64 {
        self.gaps.iter().map(|g| g.1).sum()
    }
}

/// Best-fit placement into a set of gaps keyed by (length, offset).
struct Gaps(BTreeSet<(u64, u64)>);

impl Gaps {
    fn take(&mut self, len: u64) -> Option<u64> {
        let &(gl, go) = self.0.range((len, 0)..).next()?;
        self.0.remove(&(gl, go));
        let used = align(len);
        if gl > used {
            self.0.insert((gl - used, go + used));
        }
        Some(go)
    }
}

/// One frontier and what it implies.
struct Cand {
    keep: u64,
    /// (fixed rank, destination) of the tail pieces.
    moves: Vec<(usize, u64)>,
    gaps: Gaps,
    end: u64,
    moved: u64,
}

/// Decides where every piece goes. Pieces that stay are never overlapped.
/// `free_moves`: bytes that may be moved on top of the usual allowance
/// (proportional to the obsolete bytes) — data the caller has just written,
/// whose second copy costs no more than the first.
pub fn plan(reserved: u64, pieces: &[Piece], free_moves: u64) -> Plan {
    let reserved = align(reserved);
    let mut dst: Vec<u64> = pieces.iter().map(|p| p.src.unwrap_or(0)).collect();
    // Pieces that may stay, by offset; the others are placed at the end.
    let mut fixed: Vec<usize> = (0..pieces.len())
        .filter(|&i| pieces[i].len > 0 && pieces[i].src.is_some_and(|o| o >= reserved))
        .collect();
    fixed.sort_by_key(|&i| pieces[i].src.unwrap());
    let floating: Vec<usize> =
        (0..pieces.len()).filter(|&i| pieces[i].len > 0 && !pieces[i].src.is_some_and(|o| o >= reserved)).collect();
    let src = |r: usize| pieces[fixed[r]].src.unwrap();
    let len = |r: usize| pieces[fixed[r]].len;

    // gap_before[r]: the free space between fixed piece r-1 (or the head) and
    // fixed piece r; end_after[r]: the frontier when the pieces after r move;
    // tail_bytes[r]: the bytes of the pieces after r.
    let m = fixed.len();
    let mut gap_before = Vec::with_capacity(m);
    let mut end_after = Vec::with_capacity(m);
    let mut hi = reserved;
    for r in 0..m {
        let s = align(hi);
        gap_before.push(if src(r) > s { (s, src(r) - s) } else { (s, 0) });
        hi = hi.max(src(r) + len(r));
        end_after.push(hi);
    }
    let mut tail_bytes = vec![0u64; m];
    for r in (0..m.saturating_sub(1)).rev() {
        tail_bytes[r] = tail_bytes[r + 1] + len(r + 1);
    }
    let frontier = |j: isize| align(if j >= 0 { end_after[j as usize] } else { reserved });
    // Fixed pieces largest first, for the packing.
    let mut by_size: Vec<usize> = (0..m).collect();
    by_size.sort_by(|&a, &b| len(b).cmp(&len(a)).then(a.cmp(&b)));

    // The pieces after j (j = -1: all of them) into the gaps up to j; with
    // `slide`, those that do not fit go right after the frontier, in order.
    let eval = |j: isize, slide: bool| -> Option<Cand> {
        let mut g = Gaps(BTreeSet::new());
        for r in 0..=j {
            let (o, l) = gap_before[r as usize];
            if l > 0 {
                g.0.insert((l, o));
            }
        }
        let mut moves = Vec::new();
        let mut rest = Vec::new();
        for &r in &by_size {
            if r as isize > j {
                match g.take(len(r)) {
                    Some(o) => moves.push((r, o)),
                    None if slide => rest.push(r),
                    None => return None,
                }
            }
        }
        let mut moved: u64 = moves.iter().map(|&(r, _)| len(r)).sum();
        rest.sort_unstable();
        let keep = frontier(j);
        let mut at = keep;
        for r in rest {
            if at > src(r) {
                return None; // only ever slides down
            }
            if at != src(r) {
                moved += len(r);
            }
            moves.push((r, at));
            at = align(at + len(r));
        }
        Some(Cand { keep, moves, gaps: g, end: at, moved })
    };

    // The frontier that needs no sliding: the lowest one whose whole tail
    // fits into the gaps before it (binary search; j = m-1 always fits).
    let (mut lo, mut hj) = (-1isize, m as isize - 1);
    while lo < hj {
        let mid = lo + (hj - lo) / 2;
        if eval(mid, false).is_some() {
            hj = mid;
        } else {
            lo = mid + 1;
        }
    }
    let mut best = eval(lo, false).expect("the last frontier always fits");
    // Frontiers further forward, with sliding: they close the gaps no tail
    // piece fits in (a large piece at the very end, a gap before the first
    // piece smaller than any piece). Their cost is capped in proportion to
    // the obsolete bytes (plus `free_moves`); within that the smaller file
    // wins whatever it moves, in steps of 64 bytes — differences in padding
    // alone are not worth moving data for — and then the one moving least.
    let dead: u64 = gap_before.iter().map(|g| g.1).sum();
    let budget = (4 * dead).max(64 << 20).saturating_add(free_moves);
    let score = |c: &Cand| (c.end.div_ceil(64), c.moved);
    let mut tried = std::collections::BTreeSet::new();
    let steps = 64u64;
    let all: u64 = if m > 0 { tail_bytes[0] + len(0) } else { 0 };
    for t in 0..=steps {
        // t = 0: everything slides (j = -1), when the budget allows it.
        let j = if t == 0 {
            if all > budget || m == 0 {
                continue;
            }
            -1
        } else {
            // Lowest j whose tail is at most `target` bytes.
            let target = budget / steps * t;
            (tail_bytes.partition_point(|&b| b > target) as isize).min(m as isize - 1)
        };
        if !tried.insert(j) {
            continue;
        }
        if let Some(c) = eval(j, true) {
            if score(&c) < score(&best) {
                best = c;
            }
        }
    }

    let Cand { keep, moves, mut gaps, mut end, mut moved } = best;
    for (r, to) in moves {
        dst[fixed[r]] = to;
    }
    // Pieces that must be (re)placed: largest first into the gaps, else at the end.
    let mut fl = floating;
    fl.sort_by(|&a, &b| pieces[b].len.cmp(&pieces[a].len).then(a.cmp(&b)));
    for i in fl {
        dst[i] = match gaps.take(pieces[i].len) {
            Some(o) => o,
            None => {
                let o = end;
                end = align(o + pieces[i].len);
                o
            }
        };
        if pieces[i].src.is_some() {
            moved += pieces[i].len;
        }
    }
    // The last piece needs no padding after it.
    let true_end = (0..pieces.len())
        .filter(|&i| pieces[i].len > 0)
        .map(|i| dst[i] + pieces[i].len)
        .max()
        .unwrap_or(reserved)
        .max(reserved);
    let mut gaps: Vec<(u64, u64)> = gaps.0.into_iter().map(|(l, o)| (o, l)).filter(|&(o, _)| o < true_end).collect();
    gaps.sort();
    Plan { reserved, keep_end: keep, dst, end: true_end, gaps, moved }
}

/// Copies the pieces that move (all but the not-yet-written ones) to their
/// destinations. The caller writes the pieces with `src == None` afterwards,
/// then truncates the file to `plan.end`.
pub fn apply(file: &File, path: &Path, pieces: &[Piece], plan: &Plan) -> Result<()> {
    let rd = |e: std::io::Error| format!("I/O error reading {}: {e}", path.display());
    let wr = |e: std::io::Error| format!("I/O error writing {}: {e}", path.display());
    // Three kinds of moves, in this order:
    //  * tail pieces into gaps below the frontier — every tail source lies
    //    past it, so these never land on data still to be read (parallel);
    //  * tail pieces sliding down to sit after the frontier, in increasing
    //    order of position, each copied front to back: a piece only ever
    //    overwrites bytes already read (its own, or freed ones);
    //  * pieces inside the head (the node table grew over them): they may lie
    //    partly in a gap and may be placed past the slid pieces, so they are
    //    read before anything moves and written last. Few: head growth only.
    let mut late = Vec::new();
    let mut fill = Vec::new();
    let mut slide = Vec::new();
    for (i, p) in pieces.iter().enumerate() {
        let Some(src) = p.src else { continue };
        if p.len == 0 || plan.dst[i] == src {
            continue;
        }
        if src < plan.reserved {
            let mut b = vec![0u8; p.len as usize];
            read_at(file, &mut b, src).map_err(rd)?;
            late.push((plan.dst[i], b));
        } else if plan.dst[i] < plan.keep_end {
            fill.push(i);
        } else {
            if plan.dst[i] > src {
                return Err("Internal error: a piece would slide up".into());
            }
            slide.push(i);
        }
    }
    let copy = |i: usize| -> Result<()> {
        let p = pieces[i];
        let (src, to) = (p.src.unwrap(), plan.dst[i]);
        const CHUNK: u64 = 8 << 20;
        let mut buf = vec![0u8; p.len.min(CHUNK) as usize];
        let mut at = 0;
        while at < p.len {
            let n = (p.len - at).min(CHUNK) as usize;
            read_at(file, &mut buf[..n], src + at).map_err(rd)?;
            write_at(file, &buf[..n], to + at).map_err(wr)?;
            at += n as u64;
        }
        Ok(())
    };
    fill.par_iter().try_for_each(|&i| copy(i))?;
    slide.sort_by_key(|&i| pieces[i].src);
    for i in slide {
        copy(i)?;
    }
    for (to, b) in late {
        write_at(file, &b, to).map_err(wr)?;
    }
    Ok(())
}

/// Bytes of a node's attribute block: the size the attribute table records
/// (in units of 8 B) for source-run files, count × stride for fixed records
/// (`fixed_stride`: the header's attribute stride, 0 for a multi-source file).
pub fn attr_block_len(a: &NodeAttrDesc, fixed_stride: u64) -> u64 {
    if a.attr_count == 0 {
        0
    } else if a.block_bytes8 > 0 {
        a.block_bytes8 as u64 * 8
    } else {
        a.attr_count as u64 * fixed_stride
    }
}

/// The pieces of a node table: points of node i at 2i, attributes at 2i+1.
pub fn node_pieces(descs: &[NodeDesc], attrs: &[NodeAttrDesc], fixed_stride: u64) -> Vec<Piece> {
    let mut v = Vec::with_capacity(descs.len() * 2);
    for (i, d) in descs.iter().enumerate() {
        let n = d.point_count as u64;
        v.push(Piece { src: (n > 0).then_some(d.data_offset), len: n * POINT_BYTES });
        let ab = attrs.get(i).map_or(0, |a| attr_block_len(a, fixed_stride));
        v.push(Piece { src: (ab > 0).then(|| attrs[i].attr_offset), len: ab });
    }
    v
}

/// Writes the new offsets of `node_pieces` back into the tables.
pub fn set_node_offsets(descs: &mut [NodeDesc], attrs: &mut [NodeAttrDesc], pieces: &[Piece], plan: &Plan) {
    for i in 0..descs.len() {
        if pieces[2 * i].len > 0 {
            descs[i].data_offset = plan.dst[2 * i];
        }
        if let Some(a) = attrs.get_mut(i) {
            if pieces[2 * i + 1].len > 0 {
                a.attr_offset = plan.dst[2 * i + 1];
            }
        }
    }
}

// ── Verification of a finished file ──────────────────────────────────────────

#[derive(Clone, Copy, Debug, Default)]
pub struct LayoutReport {
    pub file_bytes: u64,
    /// Bytes of the pieces: header, node table, attribute table, payloads,
    /// blobs, blob directory.
    pub piece_bytes: u64,
    /// Bytes no piece covers (padding included).
    pub unused: u64,
    /// The part of `unused` that alignment requires (< 8 B after a piece).
    pub padding: u64,
}

/// Accounts for every byte of a v3 file: every piece inside the file, no two
/// overlapping (an error otherwise — the file would be corrupt), and how many
/// bytes nothing uses.
pub fn check_layout(f: &OocFile) -> Result<LayoutReport> {
    let n = f.nodes.len() as u64;
    let fixed = if f.header.attr_flags & ATTR_FLAG_SOURCE_RUNS != 0 { 0 } else { f.header.attr_stride as u64 };
    let mut spans: Vec<(u64, u64, &str)> = vec![(0, HEADER_BYTES + n * NODE_DESC_BYTES, "header and node table")];
    if !f.attr_nodes.is_empty() {
        spans.push((f.header.attr_table_offset, n * NODE_ATTR_BYTES, "attribute table"));
    }
    for (i, d) in f.nodes.iter().enumerate() {
        if d.point_count > 0 {
            spans.push((d.data_offset, d.point_count as u64 * POINT_BYTES, "points"));
        }
        if let Some(a) = f.attr_nodes.get(i) {
            let l = attr_block_len(a, fixed);
            if l > 0 {
                spans.push((a.attr_offset, l, "attribute block"));
            }
        }
    }
    for e in &f.blob_dir {
        if e.size > 0 {
            spans.push((e.offset, e.size, "blob"));
        }
    }
    if !f.blob_dir.is_empty() {
        spans.push((f.header.blob_dir_offset, f.blob_dir.len() as u64 * BLOB_ENTRY_BYTES, "blob directory"));
    }
    spans.sort();
    let mut r = LayoutReport { file_bytes: f.len, ..Default::default() };
    let mut end = 0u64;
    for &(o, l, what) in &spans {
        if o < end {
            return Err(format!("{}: corrupt layout — a {what} at {o} overlaps the data before it (ends at {end})", f.path.display()));
        }
        let g = o - end;
        r.unused += g;
        if g < ALIGN && o.is_multiple_of(ALIGN) && !end.is_multiple_of(ALIGN) {
            r.padding += g;
        }
        r.piece_bytes += l;
        end = o + l;
    }
    if end > f.len {
        return Err(format!("{}: corrupt layout — data runs past the end of the file ({end} > {})", f.path.display(), f.len));
    }
    r.unused += f.len - end;
    Ok(r)
}

// ── Standalone compaction of an existing file ────────────────────────────────

#[derive(Clone, Copy, Debug, Default)]
pub struct CompactSummary {
    pub bytes_before: u64,
    pub bytes_after: u64,
    pub moved: u64,
    /// Bytes of the result no piece uses (padding, gaps nothing fits in).
    pub gap_bytes: u64,
    /// Bytes of the file before no piece uses (obsolete data, padding).
    pub unused_before: u64,
    /// The file format version (only v3 files can be compacted).
    pub version: u32,
}

impl CompactSummary {
    /// Bytes the compaction gives back.
    pub fn saved(&self) -> u64 {
        self.bytes_before.saturating_sub(self.bytes_after)
    }
}

/// The pieces of an existing file: its nodes' payloads where they are, and
/// the attribute table, the blobs (with `extra` after them) and the blob
/// directory to be written anew, with where each of those is in `pieces`.
struct FilePieces {
    pieces: Vec<Piece>,
    blobs: Vec<(BlobEntry, Vec<u8>)>,
    table_at: usize,
    blob_at: usize,
    dir_at: usize,
}

fn file_pieces(f: &OocFile, extra: &[OocBlob]) -> Result<FilePieces> {
    let n = f.nodes.len();
    let fixed = if f.header.attr_flags & ATTR_FLAG_SOURCE_RUNS != 0 { 0 } else { f.header.attr_stride as u64 };
    let mut pieces = node_pieces(&f.nodes, &f.attr_nodes, fixed);
    let table_at = pieces.len();
    if !f.attr_nodes.is_empty() {
        pieces.push(Piece { src: None, len: n as u64 * NODE_ATTR_BYTES });
    }
    let blob_at = pieces.len();
    let mut blobs = Vec::with_capacity(f.blob_dir.len() + extra.len());
    for e in &f.blob_dir {
        blobs.push((*e, f.blob_data(e)?));
    }
    for b in extra {
        blobs.push((BlobEntry { tag: b.tag, flags: b.flags, offset: 0, size: b.data.len() as u64 }, b.data.clone()));
    }
    for (_, d) in &blobs {
        pieces.push(Piece { src: None, len: d.len() as u64 });
    }
    let dir_at = pieces.len();
    if !blobs.is_empty() {
        pieces.push(Piece { src: None, len: blobs.len() as u64 * BLOB_ENTRY_BYTES });
    }
    Ok(FilePieces { pieces, blobs, table_at, blob_at, dir_at })
}

/// Lays `file` (whose current content `f` describes) out anew, in place:
/// payloads moved per the plan, the attribute table, the blobs (plus
/// `extra`) and the directory written where the plan puts them, the header
/// and node table updated, the file cut to its new end and synced. Node
/// indices and point order do not change.
fn relayout(file: &File, path: &Path, f: &OocFile, extra: &[OocBlob], free_moves: u64) -> Result<Plan> {
    let wr = |e: std::io::Error| format!("I/O error writing {}: {e}", path.display());
    let n = f.nodes.len();
    let FilePieces { pieces, blobs, table_at, blob_at, dir_at } = file_pieces(f, extra)?;
    let pl = plan(align(HEADER_BYTES + n as u64 * NODE_DESC_BYTES), &pieces, free_moves);
    apply(file, path, &pieces, &pl)?;
    let mut descs = f.nodes.clone();
    let mut attrs = f.attr_nodes.clone();
    set_node_offsets(&mut descs, &mut attrs, &pieces, &pl);
    let mut header = f.header.clone();
    if !attrs.is_empty() {
        let mut t = Vec::with_capacity(n * NODE_ATTR_BYTES as usize);
        for a in &attrs {
            a.write_to(&mut t);
        }
        header.attr_table_offset = pl.dst[table_at];
        write_at(file, &t, header.attr_table_offset).map_err(wr)?;
    }
    if !blobs.is_empty() {
        let mut d = Vec::new();
        for (k, (e, data)) in blobs.iter().enumerate() {
            let off = if data.is_empty() { 0 } else { pl.dst[blob_at + k] };
            if !data.is_empty() {
                write_at(file, data, off).map_err(wr)?;
            }
            BlobEntry { offset: off, size: data.len() as u64, ..*e }.write_to(&mut d);
        }
        header.blob_dir_offset = pl.dst[dir_at];
        header.blob_count = blobs.len() as u32;
        write_at(file, &d, header.blob_dir_offset).map_err(wr)?;
    }
    let mut nt = Vec::with_capacity(n * NODE_DESC_BYTES as usize);
    for d in &descs {
        d.write_to(&mut nt);
    }
    write_at(file, &nt, HEADER_BYTES).map_err(wr)?;
    write_at(file, &header.to_bytes(), 0).map_err(wr)?;
    file.set_len(pl.end).map_err(wr)?;
    file.sync_all().map_err(wr)?;
    Ok(pl)
}

/// Adds metadata blobs to a v3 file just written (the merge's source list,
/// known only after the build), in place, keeping it as compact as before:
/// the blobs and the directory are laid out again with the rest and the
/// result is verified.
pub fn add_blobs(path: &Path, extra: &[OocBlob]) -> Result<LayoutReport> {
    let f = OocFile::open_structure(path)?;
    if f.version != 3 {
        return Err(format!("{} is not an OOC1 v3 file", path.display()));
    }
    let file = OpenOptions::new().read(true).write(true).open(path).map_err(|e| format!("Cannot open {}: {e}", path.display()))?;
    relayout(&file, path, &f, extra, compact_free_moves(&file_pieces(&f, extra)?.pieces))?;
    drop(file);
    check_layout(&OocFile::open(path)?)
}

/// An explicit compaction may move up to the whole payload (capped at 1 GiB),
/// as the writer may: a gap no piece fits in still closes on small files.
fn compact_free_moves(pieces: &[Piece]) -> u64 {
    pieces.iter().filter(|p| p.src.is_some()).map(|p| p.len).sum::<u64>().min(1 << 30)
}

/// What compacting `path` would do, without changing anything: the size it
/// would have afterwards, the bytes it would move and the unused bytes it has
/// now. The plan is the one `run_compact` executes, so the figures are exact.
/// A file in an older format version is reported (`version`) with
/// `bytes_after == bytes_before`: only v3 files can be compacted.
pub fn analyze_compact(path: &Path) -> Result<CompactSummary> {
    let f = OocFile::open(path)?;
    let mut s = CompactSummary { bytes_before: f.len, bytes_after: f.len, version: f.version, ..Default::default() };
    if f.version != 3 {
        return Ok(s);
    }
    s.unused_before = check_layout(&f)?.unused;
    let pieces = file_pieces(&f, &[])?.pieces;
    let pl = plan(align(HEADER_BYTES + f.nodes.len() as u64 * NODE_DESC_BYTES), &pieces, compact_free_moves(&pieces));
    if pl.end < f.len {
        s.bytes_after = pl.end;
        s.moved = pl.moved;
        s.gap_bytes = pl.gap_bytes();
    } else {
        s.gap_bytes = s.unused_before;
    }
    Ok(s)
}

/// Removes the unreferenced data from an OOC1 v3 file, in place and
/// atomically (clone, compact the clone, rename). Node indices and the
/// order of points are unchanged, so every sidecar stays valid.
pub fn run_compact(path: &Path, ctx: &Ctx) -> Result<CompactSummary> {
    ctx.phase("open target");
    let f = OocFile::open(path)?;
    if f.version != 3 {
        return Err(format!("{}: only OOC1 v3 files can be compacted (this one is v{})", path.display(), f.version));
    }
    let mut s = CompactSummary { bytes_before: f.len, version: f.version, ..Default::default() };
    s.unused_before = check_layout(&f)?.unused;
    {
        let pieces = file_pieces(&f, &[])?.pieces;
        let pl = plan(align(HEADER_BYTES + f.nodes.len() as u64 * NODE_DESC_BYTES), &pieces, compact_free_moves(&pieces));
        if pl.end >= f.len {
            s.bytes_after = f.len;
            s.gap_bytes = s.unused_before;
            ctx.info(&format!("compact: nothing to remove ({} bytes unused)", s.gap_bytes));
            return Ok(s);
        }
    }

    ctx.phase("clone target");
    let dir = path.parent().filter(|p| !p.as_os_str().is_empty()).unwrap_or(Path::new("."));
    let tmp: PathBuf = dir.join(format!(
        ".{}.compact-{}.tmp",
        path.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default(),
        std::process::id()
    ));
    let _ = std::fs::remove_file(&tmp);
    std::fs::copy(path, &tmp).map_err(|e| format!("Cannot copy {}: {e}", path.display()))?;
    struct Guard(PathBuf, bool);
    impl Drop for Guard {
        fn drop(&mut self) {
            if !self.1 {
                let _ = std::fs::remove_file(&self.0);
            }
        }
    }
    let mut guard = Guard(tmp.clone(), false);
    let file = OpenOptions::new().read(true).write(true).open(&tmp).map_err(|e| format!("Cannot open {}: {e}", tmp.display()))?;

    ctx.phase("compact");
    let pl = relayout(&file, &tmp, &f, &[], compact_free_moves(&file_pieces(&f, &[])?.pieces))?;
    drop(file);
    let rep = check_layout(&OocFile::open(&tmp)?)?;
    std::fs::rename(&tmp, path).map_err(|e| format!("Cannot replace {}: {e}", path.display()))?;
    guard.1 = true;

    s.bytes_after = pl.end;
    s.moved = pl.moved;
    s.gap_bytes = rep.unused;
    ctx.info(&format!(
        "compact: {} MB → {} MB ({} MB moved, {} bytes unused)",
        s.bytes_before >> 20,
        s.bytes_after >> 20,
        s.moved >> 20,
        s.gap_bytes
    ));
    Ok(s)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// No two pieces overlap, all are aligned and past the head, and moving
    /// them on a real file puts every piece's bytes at its destination.
    fn check(reserved: u64, pieces: &[Piece], pl: &Plan) {
        let mut spans: Vec<(u64, u64)> =
            (0..pieces.len()).filter(|&i| pieces[i].len > 0).map(|i| (pl.dst[i], pieces[i].len)).collect();
        spans.sort();
        if let Some(f) = spans.first() {
            assert!(f.0 >= align(reserved));
        }
        for w in spans.windows(2) {
            assert!(w[0].0 + w[0].1 <= w[1].0, "overlap {:?}", w);
        }
        for (i, p) in pieces.iter().enumerate() {
            if p.len > 0 {
                assert!(pl.dst[i].is_multiple_of(ALIGN) || Some(pl.dst[i]) == p.src);
                assert!(pl.dst[i] + p.len <= pl.end);
            }
        }
        let size = pieces.iter().filter_map(|p| p.src.map(|s| s + p.len)).max().unwrap_or(0) + 64;
        let data: Vec<u8> = (0..size).map(|i| (i * 7 + i / 251) as u8).collect();
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("f");
        std::fs::write(&path, &data).unwrap();
        let f = OpenOptions::new().read(true).write(true).open(&path).unwrap();
        apply(&f, &path, pieces, pl).unwrap();
        let out = std::fs::read(&path).unwrap();
        for (i, p) in pieces.iter().enumerate() {
            if let (Some(s), true) = (p.src, p.len > 0) {
                let (s, d, l) = (s as usize, pl.dst[i] as usize, p.len as usize);
                assert_eq!(&out[d..d + l], &data[s..s + l], "piece {i}");
            }
        }
    }

    #[test]
    fn tail_moves_into_gaps() {
        // head 64 | A@64 len 64 | dead 128 | B@256 len 64 | dead 64 | C@384 len 96 | D@480 len 32
        let pieces = vec![
            Piece { src: Some(64), len: 64 },
            Piece { src: Some(256), len: 64 },
            Piece { src: Some(384), len: 96 },
            Piece { src: Some(480), len: 32 },
            Piece { src: None, len: 40 },
        ];
        let pl = plan(64, &pieces, 0);
        check(64, &pieces, &pl);
        assert_eq!(pl.dst[0], 64);
        // Live bytes: 64 + 64 + 96 + 32 + 40 → packed right after the head.
        assert_eq!(pl.end, 64 + 64 + 64 + 96 + 32 + 40);
        assert_eq!(pl.gap_bytes(), 0);
    }

    #[test]
    fn large_last_piece_slides() {
        // A gap at the front no tail piece fits in whole; the big last piece
        // has to slide once small pieces before it filled the gap.
        let pieces = vec![
            Piece { src: Some(1024), len: 2048 },
            Piece { src: Some(4096), len: 256 },
            Piece { src: Some(4352), len: 256 },
            Piece { src: Some(4608), len: 8192 },
        ];
        let pl = plan(512, &pieces, 0);
        check(512, &pieces, &pl);
        assert_eq!(pl.end, 512 + 2048 + 256 + 256 + 8192);
    }

    #[test]
    fn head_growth_moves_pieces() {
        let pieces = vec![Piece { src: Some(100), len: 50 }, Piece { src: Some(160), len: 32 }];
        let pl = plan(200, &pieces, 0);
        check(200, &pieces, &pl);
        assert!(pl.dst.iter().all(|&d| d >= 200));
    }

    /// Fixed-stride (single-source) files record no block size in the
    /// attribute table: the blocks are count × stride and must be pieces too
    /// (they were not, and compaction overwrote them).
    #[test]
    fn fixed_stride_attribute_blocks_are_pieces() {
        let descs = vec![
            NodeDesc { data_offset: 1000, point_count: 3, ..Default::default() },
            NodeDesc { data_offset: 1048, point_count: 2, ..Default::default() },
        ];
        let attrs = vec![
            NodeAttrDesc { attr_offset: 1080, attr_count: 3, block_bytes8: 0 },
            NodeAttrDesc { attr_offset: 1188, attr_count: 2, block_bytes8: 0 },
        ];
        let p = node_pieces(&descs, &attrs, 36);
        assert_eq!(p[1].len, 108);
        assert_eq!(p[3].len, 72);
        assert_eq!(p[1].src, Some(1080));
        let pl = plan(256, &p, 0);
        // The blocks move with their bytes (check reads them back), and the
        // file is so small that everything slides down to the head:
        // 48 + 32 + 108 (+4 padding) + 72.
        check(256, &p, &pl);
        assert_eq!(pl.end, 256 + 48 + 32 + 112 + 72);
        assert!(pl.gap_bytes() < ALIGN);
    }

    #[test]
    fn random_layouts_stay_consistent() {
        let mut x = 0x1234_5678_9abc_def0u64;
        let mut rnd = || {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            x
        };
        for _ in 0..300 {
            let mut at = 512u64;
            let mut pieces = Vec::new();
            for _ in 0..(rnd() % 60 + 1) {
                at = align(at + if rnd() % 3 == 0 { rnd() % 4000 } else { 0 });
                let len = rnd() % 3000 + 1;
                pieces.push(Piece { src: Some(at), len });
                at += len;
            }
            for _ in 0..rnd() % 4 {
                pieces.push(Piece { src: None, len: rnd() % 500 + 1 });
            }
            let reserved = 256 + rnd() % 700;
            let pl = plan(reserved, &pieces, 0);
            check(reserved, &pieces, &pl);
            let live: u64 = pieces.iter().map(|p| align(p.len)).sum();
            assert!(pl.end <= align(reserved) + live + pl.gap_bytes() + 16);
        }
    }
}
