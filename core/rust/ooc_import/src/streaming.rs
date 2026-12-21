//! Streaming build for clouds that do not fit in memory
//! (OocCloud::buildStreaming).
//!
//! The PLAN is the top of the tree, decided before anything is built: each
//! plan cell is either a PIECE — small enough to load whole, its points routed
//! to one temporary file and later built by the in-memory builder — or a
//! VIRTUAL node split into its 8 octants, whose sample is assembled at the end
//! from quotas the pieces below it give up. With a prescan (uncompressed LAS)
//! the plan comes from a histogram before pass 1; otherwise pass 1 bins into
//! 64 fixed cells and the ones that turn out too large are split on disk.
//!
//! Same plan, same quotas, same seeds as the C++ builder, so the two write the
//! same tree.

use crate::ctx::{Ctx, Result};
use crate::format::*;
use crate::octree::{BuildProgress, TreeBuilder};
use crate::rng::{draw_sorted_sample, node_sample_rng, shuffle, SALT_OCTANT_QUOTA};
use crate::spill::{for_each_spill_chunk, load_spill, DecodeFn, RecordRouter, SpillWriter};
use crate::writer::{tree_node_bound, OocWriter, WriteSummary};
use rayon::prelude::*;
use std::path::{Path, PathBuf};
use std::sync::Mutex;

/// std::atoll: optional whitespace and sign, then leading digits; 0 if none.
fn atoll(s: &str) -> i64 {
    let t = s.trim_start();
    let (neg, digits) = match t.as_bytes().first() {
        Some(b'-') => (true, &t[1..]),
        Some(b'+') => (false, &t[1..]),
        _ => (false, t),
    };
    let mut v: i64 = 0;
    for c in digits.bytes().take_while(u8::is_ascii_digit) {
        v = v.saturating_mul(10).saturating_add((c - b'0') as i64);
    }
    if neg { -v } else { v }
}

pub type ReaderFn<'a> = dyn FnMut(&mut dyn FnMut(PointSet, i64) -> Result<()>) -> Result<()> + 'a;
pub type PrescanFn<'a> = dyn FnMut(&mut dyn FnMut(&[Point3f])) -> Result<bool> + 'a;

#[derive(Clone, Debug)]
struct PlanCell {
    bmin: [f32; 3],
    bmax: [f32; 3],
    c: [f32; 3],
    level: i32,
    child: [usize; 8],
    piece: bool,
    count: i64,
    node_idx: Option<u32>,
    path: PathBuf,
}

type Plan = Vec<PlanCell>;

fn make_cell(bmin: [f32; 3], bmax: [f32; 3], level: i32) -> PlanCell {
    let mut c = [0f32; 3];
    for k in 0..3 {
        c[k] = (bmin[k] + bmax[k]) * 0.5;
    }
    PlanCell { bmin, bmax, c, level, child: [0; 8], piece: true, count: 0, node_idx: None, path: PathBuf::new() }
}

#[inline]
fn octant_of(c: &PlanCell, p: &Point3f) -> usize {
    (p.x >= c.c[0]) as usize | (((p.y >= c.c[1]) as usize) << 1) | (((p.z >= c.c[2]) as usize) << 2)
}

#[inline]
fn route_of(plan: &Plan, from: usize, p: &Point3f) -> usize {
    let mut i = from;
    while !plan[i].piece {
        i = plan[i].child[octant_of(&plan[i], p)];
    }
    i
}

fn split_cell(plan: &mut Plan, i: usize, dir: &Path, file_seq: &mut u32) {
    let mut parent = plan[i].clone();
    parent.piece = false;
    parent.path = PathBuf::new();
    for o in 0..8 {
        let mut mn = [0f32; 3];
        let mut mx = [0f32; 3];
        for k in 0..3 {
            let hi = (o >> k) & 1 == 1;
            mn[k] = if hi { parent.c[k] } else { parent.bmin[k] };
            mx[k] = if hi { parent.bmax[k] } else { parent.c[k] };
        }
        let mut ch = make_cell(mn, mx, parent.level + 1);
        ch.path = dir.join(format!("{}.bin", *file_seq));
        *file_seq += 1;
        parent.child[o] = plan.len();
        plan.push(ch);
    }
    plan[i] = parent;
}

fn collect_pieces(plan: &Plan, from: usize, out: &mut Vec<usize>) {
    let mut stack = vec![from];
    while let Some(i) = stack.pop() {
        if plan[i].piece {
            out.push(i);
            continue;
        }
        for o in (0..8).rev() {
            stack.push(plan[i].child[o]);
        }
    }
}

// ── Histogram ────────────────────────────────────────────────────────────────
const HIST_DEPTH: i32 = 6;
const HIST_BINS: usize = 1 << (3 * HIST_DEPTH);

struct Histogram {
    base: [f32; 3],
    inv: [f32; 3],
    prefix: Vec<u64>,
}

impl Histogram {
    fn new(cell: &PlanCell) -> Self {
        let n = (1 << HIST_DEPTH) as f32;
        let mut base = [0f32; 3];
        let mut inv = [0f32; 3];
        for k in 0..3 {
            base[k] = cell.bmin[k];
            let ext = cell.bmax[k] - cell.bmin[k];
            inv[k] = if ext > 0.0 { n / ext } else { 0.0 };
        }
        Histogram { base, inv, prefix: Vec::new() }
    }

    #[inline]
    fn bin_of(&self, p: &Point3f) -> usize {
        let top = (1 << HIST_DEPTH) - 1;
        let v = [p.x, p.y, p.z];
        let mut q = [0i32; 3];
        for k in 0..3 {
            q[k] = (((v[k] - self.base[k]) * self.inv[k]) as i32).clamp(0, top);
        }
        let mut m = 0usize;
        for b in (0..HIST_DEPTH).rev() {
            m = (m << 3)
                | (((q[0] >> b) & 1) | (((q[1] >> b) & 1) << 1) | (((q[2] >> b) & 1) << 2)) as usize;
        }
        m
    }

    fn count(&self, morton: u64, rel: i32) -> u64 {
        let sh = 3 * (HIST_DEPTH - rel);
        self.prefix[((morton + 1) << sh) as usize] - self.prefix[(morton << sh) as usize]
    }
}

/// One private bin array per worker thread, summed at the end.
struct HistogramBuilder {
    per_thread: Vec<Mutex<Vec<u64>>>,
}

impl HistogramBuilder {
    fn new(threads: usize) -> Self {
        HistogramBuilder { per_thread: (0..threads.max(1)).map(|_| Mutex::new(vec![0u64; HIST_BINS])).collect() }
    }
    fn add(&self, h: &Histogram, pts: &[Point3f]) {
        let nt = self.per_thread.len();
        pts.par_chunks(1 << 15).for_each(|ch| {
            let t = rayon::current_thread_index().unwrap_or(0) % nt;
            let mut bins = self.per_thread[t].lock().unwrap_or_else(|e| e.into_inner());
            for p in ch {
                bins[h.bin_of(p)] += 1;
            }
        });
    }
    fn finish(self, h: &mut Histogram) {
        let tables: Vec<Vec<u64>> =
            self.per_thread.into_iter().map(|m| m.into_inner().unwrap_or_else(|e| e.into_inner())).collect();
        h.prefix = vec![0u64; HIST_BINS + 1];
        for b in 0..HIST_BINS {
            let s: u64 = tables.iter().map(|t| t[b]).sum();
            h.prefix[b + 1] = h.prefix[b] + s;
        }
    }
}

fn loadable_cell(count: i64, level: i32, mem_budget: i64, attr_stride: u32, p: &BuildParams) -> bool {
    let peak = count * 2 * (16 + attr_stride as i64);
    peak <= mem_budget || count <= p.leaf_max as i64 || level >= p.max_level as i32
}

struct Planner<'a> {
    dir: &'a Path,
    file_seq: u32,
    mem_budget: i64,
    attr_stride: u32,
    params: BuildParams,
    file_limit: i64,
}

impl Planner<'_> {
    fn fits(&self, count: i64, level: i32, margin: f64) -> bool {
        loadable_cell((count as f64 / margin) as i64, level, self.mem_budget, self.attr_stride, &self.params)
    }

    /// Splits `cell` while its histogram estimate does not fit.
    fn refine(&mut self, plan: &mut Plan, cell: usize, h: &Histogram, morton: u64, rel: i32, pieces: &mut i64) {
        const PLAN_MARGIN: f64 = 0.9;
        let n = h.count(morton, rel) as i64;
        plan[cell].count = n;
        let level = plan[cell].level;
        if self.fits(n, level, PLAN_MARGIN)
            || rel >= HIST_DEPTH
            || level + 1 >= self.params.max_level as i32
            || *pieces + 7 > self.file_limit
        {
            return;
        }
        split_cell(plan, cell, self.dir, &mut self.file_seq);
        *pieces += 7;
        for o in 0..8 {
            let ch = plan[cell].child[o];
            self.refine(plan, ch, h, morton * 8 + o as u64, rel + 1, pieces);
        }
    }
}

/// Moves the points at `idx` (ascending) out of `pts` into a new set, closing
/// the gaps so the survivors keep their order (extractSorted).
fn extract_sorted(pts: &mut PointSet, idx: &[i64]) -> PointSet {
    let s = pts.stride as usize;
    let n = pts.len();
    let mut taken = PointSet::with_stride(pts.stride);
    taken.reserve(idx.len());
    let mut w = 0usize;
    let mut r = 0usize;
    let move_run = |pts: &mut PointSet, w: &mut usize, r: usize, end: usize| {
        let run = end - r;
        if run > 0 && *w != r {
            pts.xyz.copy_within(r..end, *w);
            if s != 0 {
                pts.attr.copy_within(r * s..end * s, *w * s);
            }
        }
        *w += run;
    };
    for &i64v in idx {
        let i = i64v as usize;
        move_run(pts, &mut w, r, i);
        taken.append_from(pts, i);
        r = i + 1;
    }
    move_run(pts, &mut w, r, n);
    pts.xyz.truncate(w);
    pts.attr.truncate(w * s);
    taken
}

pub struct StreamingInput<'a> {
    pub reader: &'a mut ReaderFn<'a>,
    pub decoder: Option<DecodeFn<'a>>,
    pub prescan: Option<&'a mut PrescanFn<'a>>,
}

/// Whether `dir` sits in a folder a cloud client keeps in sync (OneDrive,
/// Dropbox, Google Drive, iCloud Drive, Box). The build creates and deletes
/// thousands of large temporary files: next to the output there, the sync
/// client scans, uploads and "dehydrates" them while they are in use, and
/// the file system answers late or not at all.
fn is_cloud_synced(dir: &Path) -> bool {
    let abs = std::fs::canonicalize(dir).unwrap_or_else(|_| dir.to_path_buf());
    abs.components().any(|c| {
        let n = c.as_os_str().to_string_lossy().to_ascii_lowercase();
        n.starts_with("onedrive")
            || n == "cloudstorage"            // macOS File Provider root (~/Library/CloudStorage)
            || n == "mobile documents"        // iCloud Drive
            || n.starts_with("icloud")
            || n.starts_with("dropbox")
            || n.starts_with("google drive")
            || n.starts_with("googledrive")
            || n == "box" || n.starts_with("box sync")
            || n == "sharepoint"
    })
}

/// Creates the temporary directory of a streaming build and proves it works
/// (a file can be created, written, read back and deleted).
fn make_spill_dir(parent: &Path, ctx: &Ctx) -> Result<tempfile::TempDir> {
    let usable = |base: &Path| -> std::result::Result<tempfile::TempDir, String> {
        let t = tempfile::Builder::new()
            .prefix(".ooc_tmp_")
            .tempdir_in(base)
            .map_err(|e| format!("cannot create it in {}: {e}", base.display()))?;
        let probe = t.path().join("probe");
        crate::spill::retry_io(|| {
            std::fs::write(&probe, b"ooc")?;
            let back = std::fs::read(&probe)?;
            std::fs::remove_file(&probe)?;
            if back == b"ooc" { Ok(()) } else { Err(std::io::Error::other("read back different data")) }
        })
        .map_err(|e| format!("{} is not usable: {e}", base.display()))?;
        Ok(t)
    };

    // 1. Explicit choice.
    if let Some(d) = std::env::var_os("OOC_TMPDIR").filter(|d| !d.is_empty()) {
        let d = PathBuf::from(d);
        return usable(&d).map_err(|e| format!("Temporary directory (OOC_TMPDIR): {e}"));
    }
    // 2. Next to the output (same volume: no copy, and room for the file) —
    //    unless a sync client watches that folder.
    let synced = is_cloud_synced(parent);
    if !synced {
        match usable(parent) {
            Ok(t) => return Ok(t),
            Err(e) => ctx.warn(&format!("buildStreaming: temporary directory next to the output: {e}; trying the system one")),
        }
    } else {
        ctx.info(&format!(
            "buildStreaming: {} is cloud-synced; keeping the temporary files in the system temp folder instead",
            parent.display()
        ));
    }
    // 3. The system temporary folder; last resort next to the output.
    match usable(&std::env::temp_dir()) {
        Ok(t) => Ok(t),
        Err(e) if synced => {
            ctx.warn(&format!("buildStreaming: system temp folder: {e}; using the output folder"));
            usable(parent).map_err(|e2| format!("Cannot create a temporary directory: {e2}"))
        }
        Err(e) => Err(format!("Cannot create a temporary directory: {e}")),
    }
}

pub fn build_streaming(
    out_path: &Path,
    raw_bmin: [f32; 3],
    raw_bmax: [f32; 3],
    input: StreamingInput<'_>,
    params: &BuildParams,
    src: &SourceInfo,
    ctx: &Ctx,
) -> Result<WriteSummary> {
    validate_build_params(params).map_err(|e| format!("Invalid build parameters: {e}"))?;
    let bmin = [raw_bmin[0] - 0.001, raw_bmin[1] - 0.001, raw_bmin[2] - 0.001];
    let bmax = [raw_bmax[0] + 0.001, raw_bmax[1] + 0.001, raw_bmax[2] + 0.001];
    if !(bmin.iter().chain(bmax.iter()).all(|v| v.is_finite())) {
        return Err("The source's bounding box is not finite; cannot plan a streaming build".into());
    }

    let attr_stride = src.build_record_stride();
    let stride = attr_stride as usize;
    let mut decode: Option<DecodeFn<'_>> = if attr_stride != 0 { input.decoder } else { None };
    let mut rec_len = 16 + stride;
    let mut layout_fixed = false;

    let parent = out_path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .map(Path::to_path_buf)
        .unwrap_or_else(|| PathBuf::from("."));
    let tmp = make_spill_dir(&parent, ctx)?;
    let dir = tmp.path().to_path_buf();

    // ── Memory budget ────────────────────────────────────────────────────────
    const MEMORY_SAFETY_FACTOR: f64 = 0.5;
    const FALLBACK_BUDGET_BYTES: i64 = 1_000_000_000;
    let peak_bytes_per_point = 2 * (16 + attr_stride as i64);
    let mut mem_budget = if ctx.reclaimable_memory > 0 {
        (ctx.reclaimable_memory as f64 * MEMORY_SAFETY_FACTOR) as i64
    } else {
        FALLBACK_BUDGET_BYTES
    };
    if let Ok(mb) = std::env::var("OOC_BUILD_MEM_BUDGET_MB") {
        mem_budget = atoll(&mb).max(1) * 1024 * 1024;
    }
    let max_threads = ctx.threads.max(1);
    let mut prescan = input.prescan;
    if std::env::var_os("OOC_BUILD_NO_PRESCAN").is_some() {
        prescan = None;
    }

    let mut planner = Planner {
        dir: &dir,
        file_seq: 0,
        mem_budget,
        attr_stride,
        params: *params,
        file_limit: ctx.file_limit.max(64) as i64,
    };

    // ── Plan ─────────────────────────────────────────────────────────────────
    let mut plan: Plan = vec![make_cell(bmin, bmax, 0)];
    plan[0].path = dir.join(format!("{}.bin", planner.file_seq));
    planner.file_seq += 1;

    let have_prescan = prescan.is_some();
    if let Some(ps) = prescan {
        ctx.phase("prescan");
        let mut h = Histogram::new(&plan[0]);
        let hb = HistogramBuilder::new(max_threads);
        let complete = ps(&mut |pts: &[Point3f]| hb.add(&h, pts))?;
        if !complete {
            return Err("Cannot read the source for the planning pass".into());
        }
        hb.finish(&mut h);
        let mut pieces = 1i64;
        planner.refine(&mut plan, 0, &h, 0, 0, &mut pieces);
    } else {
        split_cell(&mut plan, 0, &dir, &mut planner.file_seq);
        for o in 0..8 {
            let ch = plan[0].child[o];
            split_cell(&mut plan, ch, &dir, &mut planner.file_seq);
        }
    }

    // ── Pass 1: stream the source, bin each point into its piece ─────────────
    let mut pass1: Vec<usize> = Vec::new();
    collect_pieces(&plan, 0, &mut pass1);
    let mut slot_of_cell = vec![-1i32; plan.len()];
    for (s, &c) in pass1.iter().enumerate() {
        slot_of_cell[c] = s as i32;
    }
    ctx.info(&format!(
        "buildStreaming: plan {} {} pieces, budget {} MB",
        if have_prescan { "from prescan," } else { "fixed (no prescan)," },
        pass1.len(),
        mem_budget / (1024 * 1024)
    ));

    ctx.phase("pass 1: read + bin");
    let mut spill = SpillWriter::open(pass1.iter().map(|&c| plan[c].path.clone()).collect())?;
    let mut router = RecordRouter::new(pass1.len(), max_threads);
    let mut pass1_counts = vec![0i64; pass1.len()];
    let mut total_n: i64 = 0;
    {
        let plan_ref = &plan;
        let slot_ref = &slot_of_cell;
        let mut on_batch = |batch: PointSet, total: i64| -> Result<()> {
            if batch.stride != attr_stride || !batch.is_consistent() {
                return Err(format!(
                    "Reader emitted attribute records of the wrong size ({} vs {})",
                    batch.stride, attr_stride
                ));
            }
            if batch.is_empty() {
                return Ok(());
            }
            if spill.failed() {
                return Err(format!("I/O error writing the temporary files ({})", spill.error()));
            }
            // Whether the decoder rebuilds batch.xyz bit-exactly: on the whole
            // first batch before choosing the compact layout, then sparsely.
            let agrees = |d: DecodeFn<'_>, step: usize| {
                (0..batch.len()).step_by(step).all(|i| d(batch.attr_at(i)).bits_eq(&batch.xyz[i]))
            };
            if !layout_fixed {
                if let Some(d) = decode {
                    if !agrees(d, 1) {
                        ctx.warn("buildStreaming: point decoder disagrees with the reader; keeping the full record in the temporary files");
                        decode = None;
                    }
                }
                rec_len = if decode.is_some() { 0 } else { 16 } + stride;
                layout_fixed = true;
            } else if let Some(d) = decode {
                if !agrees(d, 4093) {
                    return Err("Point decoder disagrees with the reader part-way through the file".into());
                }
            }
            let pt_len = rec_len - stride;
            router.route(
                batch.len(),
                rec_len,
                &mut spill,
                |i| slot_ref[route_of(plan_ref, 0, &batch.xyz[i])],
                |rec, i| {
                    if pt_len != 0 {
                        rec[..16].copy_from_slice(&batch.xyz[i].to_bytes());
                    }
                    if stride != 0 {
                        rec[pt_len..].copy_from_slice(batch.attr_at(i));
                    }
                },
                &mut pass1_counts,
            );
            total_n += batch.len() as i64;
            ctx.progress(total_n, total)
        };
        let read_res = (input.reader)(&mut on_batch);
        let spill_ok = spill.finish();
        read_res?;
        if !spill_ok {
            return Err(format!("I/O error writing the temporary files ({})", spill.error()));
        }
    }
    if total_n == 0 {
        return Err("The source contains no points".into());
    }
    for (s, &c) in pass1.iter().enumerate() {
        plan[c].count = pass1_counts[s];
    }
    ctx.info(&format!(
        "buildStreaming: binned {} pts into {} pieces, {} B/record {}",
        total_n,
        pass1.len(),
        rec_len,
        if decode.is_some() { "(point rebuilt from record)" } else { "" }
    ));

    // ── Split the pieces that turned out too large ───────────────────────────
    ctx.phase("pass 2: split on disk");
    let mut split_count = 0;
    {
        let mut work: Vec<usize> =
            pass1.iter().copied().filter(|&c| !planner.fits(plan[c].count, plan[c].level, 1.0)).collect();
        while let Some(cell) = work.pop() {
            ctx.check_cancel()?;
            let base = plan[cell].clone();
            if base.level + 1 >= params.max_level as i32 {
                continue; // a leaf anyway
            }
            let mut h = Histogram::new(&base);
            {
                let hb = HistogramBuilder::new(max_threads);
                for_each_spill_chunk(&base.path, base.count, stride, rec_len, decode, |_, pts| hb.add(&h, pts))?;
                hb.finish(&mut h);
            }
            let mut pieces = 1i64;
            split_cell(&mut plan, cell, &dir, &mut planner.file_seq);
            pieces += 7;
            for o in 0..8 {
                let ch = plan[cell].child[o];
                planner.refine(&mut plan, ch, &h, o as u64, 1, &mut pieces);
            }

            let mut sub: Vec<usize> = Vec::new();
            collect_pieces(&plan, cell, &mut sub);
            let mut slot = vec![-1i32; plan.len()];
            for (s, &c) in sub.iter().enumerate() {
                slot[c] = s as i32;
            }
            let mut out = SpillWriter::open(sub.iter().map(|&c| plan[c].path.clone()).collect())?;
            let mut rr = RecordRouter::new(sub.len(), max_threads);
            let mut sub_counts = vec![0i64; sub.len()];
            let plan_ref = &plan;
            let read_res = for_each_spill_chunk(&base.path, base.count, stride, rec_len, decode, |raw, pts| {
                rr.route(
                    pts.len(),
                    rec_len,
                    &mut out,
                    |i| slot[route_of(plan_ref, cell, &pts[i])],
                    |rec, i| rec.copy_from_slice(&raw[i * rec_len..(i + 1) * rec_len]),
                    &mut sub_counts,
                );
            });
            let ok = out.finish();
            read_res?;
            if !ok {
                return Err(format!("I/O error splitting a temporary file ({})", out.error()));
            }
            std::fs::remove_file(&base.path).ok();
            split_count += 1;
            ctx.info(&format!(
                "    split on disk: level {} {} pts -> {} pieces",
                base.level,
                base.count,
                sub.len()
            ));
            for (s, &c) in sub.iter().enumerate() {
                plan[c].count = sub_counts[s];
                if !planner.fits(plan[c].count, plan[c].level, 1.0) {
                    work.push(c);
                }
            }
        }
    }

    // ── Subtree totals, node bound, output ───────────────────────────────────
    for i in (0..plan.len()).rev() {
        if plan[i].piece {
            continue;
        }
        let sum: i64 = plan[i].child.iter().map(|&ch| plan[ch].count).sum();
        plan[i].count = sum;
    }
    let mut pieces: Vec<usize> = Vec::new();
    let mut virtuals: Vec<usize> = Vec::new();
    for (i, c) in plan.iter().enumerate() {
        if c.count == 0 {
            continue;
        }
        if c.piece {
            pieces.push(i);
        } else {
            virtuals.push(i);
        }
    }

    ctx.phase("setup + plan");
    let mut max_nodes = virtuals.len() as u64 + 16;
    for &p in &pieces {
        max_nodes += tree_node_bound(plan[p].count, plan[p].level, params);
    }
    let max_nodes = max_nodes.max(4096);
    let w = OocWriter::create(out_path, src, params, total_n as u64, bmin, bmax, max_nodes)?;

    // Nodes in plan order — the root first, so it is node 0.
    for i in 0..plan.len() {
        if plan[i].count == 0 {
            continue;
        }
        let c = &plan[i];
        plan[i].node_idx = Some(w.new_node(c.level, c.bmin, c.bmax)?);
    }
    for &v in &virtuals {
        let vi = plan[v].node_idx.ok_or("virtual node without a slot")?;
        for o in 0..8 {
            if let Some(ch) = plan[plan[v].child[o]].node_idx {
                w.link_child(vi, o, ch)?;
            }
        }
    }

    // ── Quotas: each virtual node's sample, as shares of its pieces ──────────
    #[derive(Clone, Copy)]
    struct Share {
        virt: usize,
        count: i64,
    }
    let mut shares: Vec<Vec<Share>> = vec![Vec::new(); plan.len()];
    let mut avail = vec![0i64; plan.len()];
    for &p in &pieces {
        avail[p] = plan[p].count - 1;
    }
    {
        let mut under: Vec<usize> = Vec::new();
        let mut rem: Vec<(f64, usize)> = Vec::new();
        for &v in &virtuals {
            under.clear();
            collect_pieces(&plan, v, &mut under);
            let total: i64 = under.iter().map(|&p| avail[p]).sum();
            let k = (params.internal_max as i64).min(total);
            if k <= 0 {
                continue;
            }
            let mut given = 0i64;
            rem.clear();
            for &p in &under {
                let a = avail[p];
                if a <= 0 {
                    continue;
                }
                let exact = k as f64 * a as f64 / total as f64;
                let s = a.min(exact as i64);
                if s > 0 {
                    shares[p].push(Share { virt: v, count: s });
                }
                avail[p] -= s;
                given += s;
                rem.push((exact - s as f64, p));
            }
            rem.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap_or(std::cmp::Ordering::Equal));
            let mut r = 0;
            while given < k && r < rem.len() {
                let p = rem[r].1;
                r += 1;
                if avail[p] <= 0 {
                    continue;
                }
                let sh = &mut shares[p];
                match sh.last_mut() {
                    Some(last) if last.virt == v => last.count += 1,
                    _ => sh.push(Share { virt: v, count: 1 }),
                }
                avail[p] -= 1;
                given += 1;
            }
        }
    }

    // ── Pass 2: build the pieces, in waves that fit the budget ───────────────
    let mut order = pieces.clone();
    order.sort_by(|&a, &b| plan[b].count.cmp(&plan[a].count));
    let mut waves: Vec<Vec<usize>> = Vec::new();
    {
        let mut cur: Vec<usize> = Vec::new();
        let mut cur_bytes = 0i64;
        for &p in &order {
            let need = plan[p].count * peak_bytes_per_point;
            if !cur.is_empty() && (cur_bytes + need > mem_budget || cur.len() >= max_threads) {
                waves.push(std::mem::take(&mut cur));
                cur_bytes = 0;
            }
            cur.push(p);
            cur_bytes += need;
        }
        if !cur.is_empty() {
            waves.push(cur);
        }
    }
    ctx.info(&format!(
        "buildStreaming pass 2: {} split(s) on disk; {} pieces under {} virtual nodes, in {} wave(s), budget {} MB, {} threads",
        split_count,
        pieces.len(),
        virtuals.len(),
        waves.len(),
        mem_budget / (1024 * 1024),
        max_threads
    ));

    ctx.phase("pass 2: build pieces");
    let progress = BuildProgress::new(ctx, total_n);
    let tb = TreeBuilder { w: &w, params: *params, stride, progress: Some(&progress) };
    let mut contrib: Vec<Vec<PointSet>> = vec![Vec::new(); plan.len()];
    let plan_ref = &plan;
    let shares_ref = &shares;
    let build_piece = |p: usize| -> Result<(usize, Vec<PointSet>)> {
        ctx.check_cancel()?;
        let c = &plan_ref[p];
        let mut pts = load_spill(&c.path, stride, decode)?;
        if pts.len() as i64 != c.count {
            return Err(format!(
                "Temporary file for a piece holds {} points, expected {}",
                pts.len(),
                c.count
            ));
        }
        let sh = &shares_ref[p];
        let mut out: Vec<PointSet> = Vec::new();
        if !sh.is_empty() {
            let total: i64 = sh.iter().map(|s| s.count).sum();
            let mut rng = node_sample_rng(&c.bmin, &c.bmax, c.level, SALT_OCTANT_QUOTA);
            let mut sel = Vec::new();
            draw_sorted_sample(total, pts.len() as i64, &mut rng, &mut sel);
            let taken = extract_sorted(&mut pts, &sel);
            let mut label: Vec<u32> = Vec::with_capacity(total as usize);
            for (j, s) in sh.iter().enumerate() {
                label.extend(std::iter::repeat_n(j as u32, s.count as usize));
            }
            shuffle(&mut label, &mut rng);
            out = sh
                .iter()
                .map(|s| {
                    let mut ps = PointSet::with_stride(attr_stride);
                    ps.reserve(s.count as usize);
                    ps
                })
                .collect();
            for (i, &l) in label.iter().enumerate() {
                out[l as usize].append_from(&taken, i);
            }
        }
        let node = c.node_idx.ok_or("piece without a node slot")?;
        tb.build_node(pts, c.bmin, c.bmax, c.level, node)?;
        Ok((p, out))
    };
    for wave in &waves {
        let results: Vec<(usize, Vec<PointSet>)> =
            wave.par_iter().map(|&p| build_piece(p)).collect::<Result<Vec<_>>>()?;
        for (p, out) in results {
            contrib[p] = out;
        }
        ctx.check_cancel()?;
    }

    // ── Virtual nodes: their samples, assembled from the pieces' shares ──────
    ctx.phase("skeleton");
    {
        let mut slot_of = vec![usize::MAX; plan.len()];
        let mut samples: Vec<PointSet> = Vec::with_capacity(virtuals.len());
        for (j, &v) in virtuals.iter().enumerate() {
            slot_of[v] = j;
            samples.push(PointSet::with_stride(attr_stride));
        }
        for &p in &pieces {
            let sh = &shares[p];
            let got = std::mem::take(&mut contrib[p]);
            for (j, ps) in got.into_iter().enumerate().take(sh.len()) {
                let dst = &mut samples[slot_of[sh[j].virt]];
                dst.extend(ps);
            }
        }
        for (j, &v) in virtuals.iter().enumerate() {
            let node = plan[v].node_idx.ok_or("virtual node without a slot")?;
            let s = std::mem::take(&mut samples[j]);
            w.write_node_payload(node, &s.xyz, &s.attr)?;
            progress.tick(s.len())?;
        }
    }

    ctx.phase("finalize");
    let summary = w.finalize()?;
    ctx.info(&format!(
        "buildStreaming done: nodes= {} written= {} MB, {} bytes unused (alignment)",
        summary.nodes,
        summary.file_bytes / (1024 * 1024),
        summary.unused_bytes
    ));
    drop(tmp);
    Ok(summary)
}

#[cfg(test)]
mod tmpdir_tests {
    use super::*;

    #[test]
    fn cloud_folders_are_recognised() {
        for p in [
            "/Users/a/OneDrive - Azienda/Rilievi",
            "/Users/a/Library/CloudStorage/OneDrive-Azienda/x",
            "/Users/a/Library/Mobile Documents/com~apple~CloudDocs/x",
            "C:/Users/a/Dropbox/x",
            "/Users/a/Google Drive/x",
        ] {
            assert!(is_cloud_synced(Path::new(p)), "{p}");
        }
        for p in ["/Users/a/Develop/data", "/Volumes/Disk/rilievi", "/tmp"] {
            assert!(!is_cloud_synced(Path::new(p)), "{p}");
        }
    }

    #[test]
    fn timeouts_are_retried_but_disk_full_is_not() {
        use std::io::{Error, ErrorKind};
        assert!(crate::spill::is_transient(&Error::from(ErrorKind::TimedOut)));
        assert!(!crate::spill::is_transient(&Error::from(ErrorKind::PermissionDenied)));
        let mut n = 0;
        let r = crate::spill::retry_io(|| {
            n += 1;
            if n < 3 { Err(Error::from(ErrorKind::TimedOut)) } else { Ok(n) }
        });
        assert_eq!(r.unwrap(), 3);
    }
}
