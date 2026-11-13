//! Octree construction (buildNode / buildRange / build in OocCloud.cpp).
//!
//! The algorithm is the C++ one, step for step, so both produce the same
//! tree: a node keeps a uniform random sample of `internal_max` points (seeded
//! from its box and level), the survivors are counting-sorted into octants in
//! fixed blocks — a stable partition whatever ran each block — and the
//! children recurse on contiguous slices, alternating between two buffers.
//!
//! What differs is how the parallel pieces get their memory. The C++ code
//! hands raw pointers to OpenMP tasks and relies on the index arithmetic to
//! keep them apart; here each block and each child receives its own
//! `&mut` sub-slice, carved out with `split_at_mut`, so disjointness is proved
//! by the compiler rather than assumed.

use crate::ctx::{Ctx, Result};
use crate::format::*;
use crate::rng::{draw_sorted_sample, node_sample_rng};
use crate::writer::{tree_node_bound, OocWriter, WriteSummary};
use rayon::prelude::*;
use std::path::Path;
use std::sync::atomic::{AtomicI64, Ordering};

const PART_BLOCK: usize = 1 << 16;

/// A mutable view of `len` points and their attribute records.
pub struct PtsMut<'a> {
    pub xyz: &'a mut [Point3f],
    pub attr: &'a mut [u8],
}

/// Points placed into nodes so far, reported to the host in steps of ~0.5%.
/// Every point ends in exactly one node (an internal node keeps a sample and
/// hands the rest down), so the count of points written is the tree's
/// progress, and it reaches `total` when the last payload is written.
pub struct BuildProgress<'a> {
    ctx: &'a Ctx,
    done: AtomicI64,
    reported: AtomicI64,
    total: i64,
}

impl<'a> BuildProgress<'a> {
    pub fn new(ctx: &'a Ctx, total: i64) -> Self {
        BuildProgress { ctx, done: AtomicI64::new(0), reported: AtomicI64::new(0), total }
    }

    /// `n` more points are in place. Also the cancellation point of the build.
    pub fn tick(&self, n: usize) -> Result<()> {
        let d = self.done.fetch_add(n as i64, Ordering::Relaxed) + n as i64;
        let r = self.reported.load(Ordering::Relaxed);
        if d - r >= (self.total / 200).max(1)
            && self.reported.compare_exchange(r, d, Ordering::Relaxed, Ordering::Relaxed).is_ok()
        {
            return self.ctx.progress(d.min(self.total), self.total);
        }
        self.ctx.check_cancel()
    }
}

pub struct TreeBuilder<'w> {
    pub w: &'w OocWriter,
    pub params: BuildParams,
    pub stride: usize,
    pub progress: Option<&'w BuildProgress<'w>>,
}

#[inline]
fn octant_of(c: &[f32; 3], p: &Point3f) -> usize {
    (p.x >= c[0]) as usize | (((p.y >= c[1]) as usize) << 1) | (((p.z >= c[2]) as usize) << 2)
}

/// fn(i) for every i in [lo, hi) not in `sel` (sorted).
#[inline]
fn for_survivors(sel: &[i64], lo: usize, hi: usize, mut f: impl FnMut(usize)) {
    let mut it = sel.partition_point(|&s| (s as usize) < lo);
    let mut i = lo;
    while i < hi {
        let stop = if it < sel.len() && (sel[it] as usize) < hi { sel[it] as usize } else { hi };
        while i < stop {
            f(i);
            i += 1;
        }
        if stop < hi {
            i += 1;
            it += 1;
        }
    }
}

/// Splits `rest` in front, `n` elements at a time.
fn take_front<'a, T>(rest: &mut &'a mut [T], n: usize) -> &'a mut [T] {
    let (head, tail) = std::mem::take(rest).split_at_mut(n);
    *rest = tail;
    head
}

impl<'w> TreeBuilder<'w> {
    #[inline]
    fn tick(&self, n: usize) -> Result<()> {
        match self.progress {
            Some(p) => p.tick(n),
            None => Ok(()),
        }
    }

    pub fn is_leaf(&self, count: usize, level: i32) -> bool {
        count <= self.params.leaf_max as usize || level >= self.params.max_level as i32
    }

    /// Builds the subtree rooted at `idx` from an owned point set.
    pub fn build_node(
        &self,
        mut pts: PointSet,
        bmin: [f32; 3],
        bmax: [f32; 3],
        level: i32,
        idx: u32,
    ) -> Result<()> {
        let n = pts.len();
        if !pts.is_consistent() || pts.stride as usize != self.stride {
            return Err("Point set and attribute records are out of step".into());
        }
        // The second buffer only ever receives the survivors: n − k points.
        let scratch_n = if self.is_leaf(n, level) {
            0
        } else {
            n - (self.params.internal_max as usize).min(n)
        };
        let mut sx = vec![Point3f::default(); scratch_n];
        let mut sa = vec![0u8; scratch_n * self.stride];
        self.build_range(
            PtsMut { xyz: &mut pts.xyz, attr: &mut pts.attr },
            PtsMut { xyz: &mut sx, attr: &mut sa },
            bmin,
            bmax,
            level,
            idx,
        )
    }

    /// One octree node over src (all of it), with dst as the partition target.
    pub fn build_range(
        &self,
        src: PtsMut<'_>,
        dst: PtsMut<'_>,
        bmin: [f32; 3],
        bmax: [f32; 3],
        level: i32,
        idx: u32,
    ) -> Result<()> {
        let count = src.xyz.len();
        let stride = self.stride;
        self.w.update_node(idx, |nd| {
            nd.bmin = bmin;
            nd.bmax = bmax;
            nd.level = level;
        })?;

        if self.is_leaf(count, level) {
            self.w.write_node_payload(idx, src.xyz, src.attr)?;
            return self.tick(count);
        }

        // ── Subsample, written at once ───────────────────────────────────────
        let k = (self.params.internal_max as usize).min(count);
        let mut sel: Vec<i64> = Vec::new();
        {
            let mut rng = node_sample_rng(&bmin, &bmax, level, 0);
            draw_sorted_sample(k as i64, count as i64, &mut rng, &mut sel);
        }
        {
            let mut xs = Vec::with_capacity(k);
            let mut at = Vec::with_capacity(k * stride);
            for &r in &sel {
                let i = r as usize;
                xs.push(src.xyz[i]);
                at.extend_from_slice(&src.attr[i * stride..(i + 1) * stride]);
            }
            self.w.write_node_payload(idx, &xs, &at)?;
            self.tick(k)?;
        }

        // ── Stable counting-sort partition of the survivors, src → dst ───────
        let c = [
            (bmin[0] + bmax[0]) * 0.5,
            (bmin[1] + bmax[1]) * 0.5,
            (bmin[2] + bmax[2]) * 0.5,
        ];
        let survivors = count - sel.len();
        if dst.xyz.len() < survivors || dst.attr.len() < survivors * stride {
            return Err("Partition buffer too small".into());
        }
        let nb = count.div_ceil(PART_BLOCK);
        let src_x: &[Point3f] = src.xyz;
        let src_a: &[u8] = src.attr;

        let blk: Vec<[usize; 8]> = (0..nb)
            .into_par_iter()
            .map(|b| {
                let lo = b * PART_BLOCK;
                let hi = count.min(lo + PART_BLOCK);
                let mut cnt = [0usize; 8];
                for_survivors(&sel, lo, hi, |i| cnt[octant_of(&c, &src_x[i])] += 1);
                cnt
            })
            .collect();

        let mut counts = [0usize; 8];
        for b in &blk {
            for o in 0..8 {
                counts[o] += b[o];
            }
        }
        if counts.iter().sum::<usize>() != survivors {
            return Err("Partition count mismatch".into());
        }

        {
            // Each block gets, for every octant, the exact run of dst it fills:
            // octant-major, block-minor — the layout a serial pass produces.
            let mut bx: Vec<Vec<&mut [Point3f]>> = (0..nb).map(|_| Vec::with_capacity(8)).collect();
            let mut ba: Vec<Vec<&mut [u8]>> = (0..nb).map(|_| Vec::with_capacity(8)).collect();
            let mut rest_x: &mut [Point3f] = &mut dst.xyz[..survivors];
            let mut rest_a: &mut [u8] = &mut dst.attr[..survivors * stride];
            for o in 0..8 {
                for b in 0..nb {
                    bx[b].push(take_front(&mut rest_x, blk[b][o]));
                    ba[b].push(take_front(&mut rest_a, blk[b][o] * stride));
                }
            }
            bx.into_par_iter().zip(ba).enumerate().for_each(|(b, (mut xs, mut ats))| {
                let lo = b * PART_BLOCK;
                let hi = count.min(lo + PART_BLOCK);
                let mut pos = [0usize; 8];
                for_survivors(&sel, lo, hi, |i| {
                    let o = octant_of(&c, &src_x[i]);
                    let p = pos[o];
                    xs[o][p] = src_x[i];
                    if stride != 0 {
                        ats[o][p * stride..(p + 1) * stride]
                            .copy_from_slice(&src_a[i * stride..(i + 1) * stride]);
                    }
                    pos[o] = p + 1;
                });
            });
        }
        drop(sel);
        drop(blk);

        // ── Children: allocate and link first, then recurse in parallel ──────
        struct Child<'a> {
            src: PtsMut<'a>,
            dst: PtsMut<'a>,
            bmin: [f32; 3],
            bmax: [f32; 3],
            idx: u32,
        }
        let mut children: Vec<Child<'_>> = Vec::with_capacity(8);
        let mut rest_dx: &mut [Point3f] = &mut dst.xyz[..survivors];
        let mut rest_da: &mut [u8] = &mut dst.attr[..survivors * stride];
        let mut rest_sx: &mut [Point3f] = &mut src.xyz[..survivors];
        let mut rest_sa: &mut [u8] = &mut src.attr[..survivors * stride];
        for (o, &n) in counts.iter().enumerate() {
            if n == 0 {
                continue;
            }
            let mut cmin = bmin;
            let mut cmax = bmax;
            for a in 0..3 {
                if (o >> a) & 1 == 1 {
                    cmin[a] = c[a];
                } else {
                    cmax[a] = c[a];
                }
            }
            let cidx = self.w.new_node(level + 1, cmin, cmax)?;
            self.w.link_child(idx, o, cidx)?;
            children.push(Child {
                // The child's points are the run just partitioned into dst;
                // its partition target is the same range of src, already read.
                src: PtsMut { xyz: take_front(&mut rest_dx, n), attr: take_front(&mut rest_da, n * stride) },
                dst: PtsMut { xyz: take_front(&mut rest_sx, n), attr: take_front(&mut rest_sa, n * stride) },
                bmin: cmin,
                bmax: cmax,
                idx: cidx,
            });
        }

        children
            .into_par_iter()
            .try_for_each(|ch| self.build_range(ch.src, ch.dst, ch.bmin, ch.bmax, level + 1, ch.idx))
    }
}

/// Bounding box of a point set, with the C++ comparison forms.
pub fn compute_bbox(pts: &[Point3f]) -> ([f32; 3], [f32; 3]) {
    let first = pts[0];
    let init = ([first.x, first.y, first.z], [first.x, first.y, first.z]);
    pts.par_chunks(1 << 16)
        .map(|ch| {
            let (mut mn, mut mx) = init;
            for p in ch {
                let v = [p.x, p.y, p.z];
                for k in 0..3 {
                    if v[k] < mn[k] {
                        mn[k] = v[k];
                    }
                    if mx[k] < v[k] {
                        mx[k] = v[k];
                    }
                }
            }
            (mn, mx)
        })
        .reduce(
            || init,
            |(amn, amx), (bmn, bmx)| {
                let mut mn = amn;
                let mut mx = amx;
                for k in 0..3 {
                    if bmn[k] < mn[k] {
                        mn[k] = bmn[k];
                    }
                    if mx[k] < bmx[k] {
                        mx[k] = bmx[k];
                    }
                }
                (mn, mx)
            },
        )
}

/// In-memory build (OocCloud::build).
pub fn build(
    out_path: &Path,
    pts: PointSet,
    params: &BuildParams,
    src: &SourceInfo,
    ctx: &Ctx,
) -> Result<WriteSummary> {
    if pts.is_empty() {
        return Err("OocCloud::build: empty point set".into());
    }
    validate_build_params(params).map_err(|e| format!("Invalid build parameters: {e}"))?;
    if pts.stride != src.attr_record_stride() {
        return Err(format!(
            "Point set stride {} does not match source info stride {}",
            pts.stride,
            src.attr_record_stride()
        ));
    }
    if !pts.is_consistent() {
        return Err("Point set attribute array has the wrong size".into());
    }

    ctx.phase("bbox");
    let (mut bmin, mut bmax) = compute_bbox(&pts.xyz);
    for k in 0..3 {
        bmin[k] -= 0.001;
        bmax[k] += 0.001;
    }

    ctx.phase("output setup");
    let total = pts.len() as u64;
    let max_nodes = tree_node_bound(total as i64, 0, params).max(1024);
    let w = OocWriter::create(out_path, src, params, total, bmin, bmax, max_nodes)?;
    ctx.info(&format!(
        "Building octree for {} points (internalMax= {} leafMax= {} maxLevel= {} )...",
        total, params.internal_max, params.leaf_max, params.max_level
    ));

    ctx.phase("octree build");
    let root = w.new_node(0, bmin, bmax)?;
    let progress = BuildProgress::new(ctx, total as i64);
    let tb = TreeBuilder {
        w: &w,
        params: *params,
        stride: src.attr_record_stride() as usize,
        progress: Some(&progress),
    };
    tb.build_node(pts, bmin, bmax, 0, root)?;

    ctx.phase("finalize");
    let s = w.finalize()?;
    ctx.info(&format!("  Nodes: {}  Written: {} MB", s.nodes, s.file_bytes / (1024 * 1024)));
    Ok(s)
}
