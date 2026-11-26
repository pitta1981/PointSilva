//! OOC1 v3 file writer.
//!
//! Layout (see OocFormat.h):
//!
//!   [OocHeader 256 B][NodeDesc × maxNodes][NodeAttrDesc × maxNodes][pad 64]
//!   [point payload][attribute payload][blob payload][blob directory]
//!
//! The header and index region is reserved up front for an upper bound on the
//! node count; node payloads are appended concurrently by the builder threads,
//! each claiming its byte range with one atomic add; the index is written last.
//!
//! What the C++ writer trusts, this one checks: a payload that would run past
//! its region, a node slot past the reserved table and — at finalize — any
//! difference between the points declared and the points actually written are
//! all reported as errors instead of producing a silently inconsistent file.

use crate::compact;
use crate::ctx::Result;
use crate::format::*;
use std::fs::{File, OpenOptions};
use std::io;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
use std::sync::{Mutex, MutexGuard};

#[cfg(unix)]
pub(crate) fn write_at(f: &File, buf: &[u8], off: u64) -> io::Result<()> {
    use std::os::unix::fs::FileExt;
    f.write_all_at(buf, off)
}

#[cfg(windows)]
pub(crate) fn write_at(f: &File, mut buf: &[u8], mut off: u64) -> io::Result<()> {
    use std::os::windows::fs::FileExt;
    while !buf.is_empty() {
        let n = f.seek_write(buf, off)?;
        if n == 0 {
            return Err(io::Error::new(io::ErrorKind::WriteZero, "write returned 0"));
        }
        buf = &buf[n..];
        off += n as u64;
    }
    Ok(())
}

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

/// Distribution-independent upper bound on the node count of a subtree
/// holding `n_pts` points from `start_level` (treeNodeBound in OocCloud.cpp).
pub fn tree_node_bound(n_pts: i64, start_level: i32, p: &BuildParams) -> u64 {
    if n_pts <= 0 {
        return 0;
    }
    let mut geo: u64 = 0;
    let mut level_nodes: u64 = 1;
    let mut lv = start_level;
    while lv <= p.max_level as i32 {
        geo = geo.saturating_add(level_nodes);
        if level_nodes > u64::MAX / 8 {
            geo = u64::MAX;
            break;
        }
        level_nodes *= 8;
        lv += 1;
    }
    let internal_max = (p.internal_max as u64).max(1);
    let cons = 8u64
        .saturating_mul(n_pts as u64 / internal_max + 1)
        .saturating_add(8);
    geo.min(cons)
}

/// What the octree builder needs from the file it writes into: node slots,
/// their boxes and links, and the one call that stores a node's points. The
/// fresh-file writer (OocWriter) and the in-place append (append.rs) both
/// provide it, so the same TreeBuilder builds subtrees for either.
pub trait NodeSink: Sync {
    fn new_node(&self, level: i32, bmin: [f32; 3], bmax: [f32; 3]) -> Result<u32>;
    fn set_node_box(&self, idx: u32, bmin: [f32; 3], bmax: [f32; 3], level: i32) -> Result<()>;
    fn link_child(&self, parent: u32, octant: usize, child: u32) -> Result<()>;
    fn write_node_payload(&self, idx: u32, xyz: &[Point3f], attr: &[u8]) -> Result<()>;
}

impl NodeSink for OocWriter {
    fn new_node(&self, level: i32, bmin: [f32; 3], bmax: [f32; 3]) -> Result<u32> {
        OocWriter::new_node(self, level, bmin, bmax)
    }
    fn set_node_box(&self, idx: u32, bmin: [f32; 3], bmax: [f32; 3], level: i32) -> Result<()> {
        self.update_node(idx, |nd| {
            nd.bmin = bmin;
            nd.bmax = bmax;
            nd.level = level;
        })
    }
    fn link_child(&self, parent: u32, octant: usize, child: u32) -> Result<()> {
        OocWriter::link_child(self, parent, octant, child)
    }
    fn write_node_payload(&self, idx: u32, xyz: &[Point3f], attr: &[u8]) -> Result<()> {
        OocWriter::write_node_payload(self, idx, xyz, attr)
    }
}

pub struct WriteSummary {
    pub nodes: u64,
    pub points: u64,
    pub file_bytes: u64,
    /// Bytes of the file no piece uses (alignment padding, a remainder of
    /// the node-table slack nothing fits in) — verified on the written file.
    pub unused_bytes: u64,
}

pub struct OocWriter {
    file: File,
    path: PathBuf,
    header: OocHeader,
    blobs: Vec<OocBlob>,
    attr_stride: u32,
    build_stride: u32,
    mask_collector: Option<std::sync::Arc<crate::mask::MaskCollector>>,
    nodes: Vec<Mutex<NodeDesc>>,
    attr_nodes: Vec<Mutex<NodeAttrDesc>>,
    node_cursor: AtomicU32,
    point_cursor: AtomicU64,
    point_region_end: u64,
    attr_cursor: AtomicU64,
    attr_region_end: u64,
    /// Multi files: per-source stored stride; empty = fixed-stride records.
    multi_strides: Vec<u32>,
}

impl OocWriter {
    /// beginOutput + openOutput + reserveRegions of the C++ builder.
    pub fn create(
        path: &Path,
        src: &SourceInfo,
        params: &BuildParams,
        total_points: u64,
        bmin: [f32; 3],
        bmax: [f32; 3],
        max_nodes: u64,
    ) -> Result<OocWriter> {
        if max_nodes == 0 || max_nodes > i32::MAX as u64 {
            return Err(format!("Unsupported node table size {max_nodes}"));
        }
        let attr_stride = src.attr_record_stride();
        let build_stride = src.build_record_stride();
        if src.mask_collector.is_some() && src.schema != AttrSchema::Multi {
            return Err("Mask propagation requires a multi-source build".into());
        }
        let mut header = OocHeader {
            total_points,
            global_bmin: bmin,
            global_bmax: bmax,
            internal_max: params.internal_max,
            leaf_max: params.leaf_max,
            max_level: params.max_level,
            origin: src.origin,
            attr_stride,
            attr_schema: src.schema as u32,
            attr_flags: (if src.store_source_index && src.schema != AttrSchema::None {
                ATTR_FLAG_SOURCE_INDEX
            } else {
                0
            }) | (if src.schema == AttrSchema::Multi { ATTR_FLAG_SOURCE_RUNS } else { 0 }),
            canon_field_mask: src.canon_field_mask,
            source_format: src.format as u32,
            source_point_rec_len: src.las_record_len,
            source_point_format: src.las_point_format,
            source_count: src.source_count,
            ..Default::default()
        };

        let mut blobs = src.blobs.clone();
        if !src.crs_wkt.is_empty() {
            blobs.push(OocBlob { tag: tag::Wkt, flags: 0, data: src.crs_wkt.as_bytes().to_vec() });
        }

        // metadataBlockBytes: header + node table (+ attr table), 64-B aligned.
        let mut meta = HEADER_BYTES + max_nodes * NODE_DESC_BYTES;
        if attr_stride != 0 {
            meta += max_nodes * NODE_ATTR_BYTES;
        }
        let data_base = (meta + 63) & !63u64;

        header.attr_table_offset =
            if attr_stride != 0 { HEADER_BYTES + max_nodes * NODE_DESC_BYTES } else { 0 };
        let point_bytes = total_points
            .checked_mul(POINT_BYTES)
            .ok_or("Point payload size overflows")?;
        let multi = src.schema == AttrSchema::Multi;
        if multi {
            let idx = src.store_source_index;
            if src.multi_strides.len() != src.source_count as usize
                || src.multi_strides.iter().any(|&m| m > attr_stride || m < multi_source_stride(0, idx))
            {
                return Err("Inconsistent multi-source record layout".into());
            }
        }
        // Fixed records: exactly total × stride. Source runs: at most that
        // (every source stride ≤ the padded one) plus one run table per node;
        // the real size is known at finalize.
        let mut attr_bytes = total_points
            .checked_mul(attr_stride as u64)
            .ok_or("Attribute payload size overflows")?;
        if multi {
            let table = RUN_HEADER_BYTES + RUN_ENTRY_BYTES * src.source_count as u64;
            attr_bytes = max_nodes
                .checked_mul(table)
                .and_then(|t| t.checked_add(attr_bytes))
                .ok_or("Attribute payload size overflows")?;
        }
        header.attr_bytes_total = attr_bytes;

        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(true)
            .open(path)
            .map_err(|e| format!("Cannot create: {} ({e})", path.display()))?;
        file.set_len(data_base)
            .map_err(|e| format!("Cannot pre-size: {} ({e})", path.display()))?;

        let nodes = (0..max_nodes).map(|_| Mutex::new(NodeDesc::default())).collect();
        let attr_nodes = if attr_stride != 0 {
            (0..max_nodes).map(|_| Mutex::new(NodeAttrDesc::default())).collect()
        } else {
            Vec::new()
        };

        Ok(OocWriter {
            file,
            path: path.to_path_buf(),
            header,
            blobs,
            attr_stride,
            build_stride,
            mask_collector: src.mask_collector.clone(),
            nodes,
            attr_nodes,
            node_cursor: AtomicU32::new(0),
            point_cursor: AtomicU64::new(data_base),
            point_region_end: data_base + point_bytes,
            attr_cursor: AtomicU64::new(data_base + point_bytes),
            attr_region_end: data_base + point_bytes + attr_bytes,
            multi_strides: if multi { src.multi_strides.clone() } else { Vec::new() },
        })
    }

    pub fn attr_stride(&self) -> u32 {
        self.attr_stride
    }

    /// Claims the next node slot (newNode).
    pub fn new_node(&self, level: i32, bmin: [f32; 3], bmax: [f32; 3]) -> Result<u32> {
        let idx = self.node_cursor.fetch_add(1, Ordering::Relaxed);
        let slot = self
            .nodes
            .get(idx as usize)
            .ok_or_else(|| format!("Node count exceeded estimate ({} slots)", self.nodes.len()))?;
        let mut nd = lock(slot);
        *nd = NodeDesc { self_idx: idx as i32, level, bmin, bmax, ..Default::default() };
        Ok(idx)
    }

    pub fn update_node(&self, idx: u32, f: impl FnOnce(&mut NodeDesc)) -> Result<()> {
        let slot = self.nodes.get(idx as usize).ok_or("Node index out of range")?;
        f(&mut lock(slot));
        Ok(())
    }

    pub fn link_child(&self, parent: u32, octant: usize, child: u32) -> Result<()> {
        self.update_node(parent, |nd| {
            nd.child_idx[octant] = child as i32;
            nd.child_mask |= 1u8 << octant;
        })
    }

    /// The one place a node's data reaches the file (writeNodePayload).
    pub fn write_node_payload(&self, idx: u32, xyz: &[Point3f], attr: &[u8]) -> Result<()> {
        let n = xyz.len() as u64;
        if n > u32::MAX as u64 {
            return Err("A node holds more than 2^32 points".into());
        }
        let stride = self.build_stride as u64;
        if attr.len() as u64 != n * stride {
            return Err(format!(
                "Node {idx}: attribute bytes ({}) do not match {} points × stride {}",
                attr.len(),
                n,
                stride
            ));
        }
        if !self.multi_strides.is_empty() {
            return self.write_multi_node(idx, xyz, attr);
        }
        let pt_bytes = n * POINT_BYTES;
        let pt_off = self.point_cursor.fetch_add(pt_bytes, Ordering::Relaxed);
        if pt_off + pt_bytes > self.point_region_end {
            return Err("More points written than the file declares (point region overflow)".into());
        }
        let mut buf = Vec::new();
        points_to_bytes(xyz, &mut buf);
        write_at(&self.file, &buf, pt_off)
            .map_err(|e| format!("I/O error writing {}: {e}", self.path.display()))?;

        let mut a_off = 0;
        if stride != 0 {
            let a_bytes = n * stride;
            a_off = self.attr_cursor.fetch_add(a_bytes, Ordering::Relaxed);
            if a_off + a_bytes > self.attr_region_end {
                return Err("Attribute region overflow".into());
            }
            write_at(&self.file, attr, a_off)
                .map_err(|e| format!("I/O error writing {}: {e}", self.path.display()))?;
        }

        self.update_node(idx, |nd| {
            nd.data_offset = pt_off;
            nd.point_count = n as u32;
        })?;
        if stride != 0 {
            let slot = self.attr_nodes.get(idx as usize).ok_or("Node index out of range")?;
            *lock(slot) = NodeAttrDesc { attr_offset: a_off, attr_count: n as u32, block_bytes8: 0 };
        }
        Ok(())
    }

    /// Multi files: the node's points regrouped by source (stable, so each
    /// source keeps its order), and its attribute block written as a run
    /// table plus one run per source at that source's own stride — the
    /// padding to the longest source record exists only while building.
    fn write_multi_node(&self, idx: u32, xyz: &[Point3f], attr: &[u8]) -> Result<()> {
        let has_index = self.header.attr_flags & ATTR_FLAG_SOURCE_INDEX != 0;
        let stride = self.attr_stride as usize;
        let work_stride = self.build_stride as usize;
        let mut records = Vec::new();
        let input = if self.mask_collector.is_some() {
            records.reserve(xyz.len() * stride);
            for record in attr.chunks_exact(work_stride) {
                records.extend_from_slice(&record[..stride]);
            }
            records.as_slice()
        } else {
            attr
        };
        let enc = encode_multi_node(idx, xyz, input, stride, &self.multi_strides, has_index)?;
        let n = xyz.len();
        let block_len = enc.block.len();

        let pt_bytes = n as u64 * POINT_BYTES;
        let pt_off = self.point_cursor.fetch_add(pt_bytes, Ordering::Relaxed);
        if pt_off + pt_bytes > self.point_region_end {
            return Err("More points written than the file declares (point region overflow)".into());
        }
        let mut buf = Vec::new();
        points_to_bytes(&enc.xyz, &mut buf);
        write_at(&self.file, &buf, pt_off).map_err(|e| format!("I/O error writing {}: {e}", self.path.display()))?;

        let a_off = self.attr_cursor.fetch_add(block_len as u64, Ordering::Relaxed);
        if a_off + block_len as u64 > self.attr_region_end {
            return Err("Attribute region overflow".into());
        }
        write_at(&self.file, &enc.block, a_off).map_err(|e| format!("I/O error writing {}: {e}", self.path.display()))?;

        self.update_node(idx, |nd| {
            nd.data_offset = pt_off;
            nd.point_count = n as u32;
        })?;
        let slot = self.attr_nodes.get(idx as usize).ok_or("Node index out of range")?;
        *lock(slot) = NodeAttrDesc { attr_offset: a_off, attr_count: n as u32, block_bytes8: (block_len / 8) as u32 };
        if let Some(mask) = &self.mask_collector {
            let flags = enc.order.iter().map(|&i| attr[i as usize * work_stride + stride]).collect();
            mask.record(idx, flags);
        }
        Ok(())
    }

    /// Index tables, blobs and directory, packed with the payloads so the
    /// file is as small as the format allows, then verified (finalizeOutput).
    pub fn finalize(mut self) -> Result<WriteSummary> {
        let point_end = self.point_cursor.load(Ordering::Relaxed);
        let attr_end = self.attr_cursor.load(Ordering::Relaxed);
        if !self.multi_strides.is_empty() && point_end == self.point_region_end && attr_end <= self.attr_region_end {
            // Source runs: the region was an upper bound; trim it to what was
            // written, so the blobs follow the last block directly.
            self.header.attr_bytes_total = attr_end - self.point_region_end;
            self.attr_region_end = attr_end;
        }
        if point_end != self.point_region_end || attr_end != self.attr_region_end {
            return Err(format!(
                "Written payload does not match the declared point count \
                 ({} of {} point bytes, {} of {} attribute bytes)",
                point_end - (self.point_region_end - self.header.total_points * POINT_BYTES),
                self.header.total_points * POINT_BYTES,
                attr_end.saturating_sub(self.point_region_end),
                self.header.attr_bytes_total
            ));
        }
        let node_count = (self.node_cursor.load(Ordering::Relaxed) as usize).min(self.nodes.len());
        let io = |e: io::Error, what: &str, p: &Path| format!("I/O error writing {what} to {}: {e}", p.display());

        // ── Layout: as small as the format allows ─────────────────────────
        // The node table was reserved for an upper bound on the node count;
        // the slack the real count leaves is filled with payloads taken from
        // the end of the file (compact.rs), and the attribute table, the
        // blobs and their directory go wherever the planner puts them. Only
        // alignment padding (< 8 B after a piece) and a remainder of the
        // slack no payload fits in can stay unused.
        let mut descs: Vec<NodeDesc> = self.nodes[..node_count].iter().map(|s| *lock(s)).collect();
        let has_table = self.header.attr_table_offset != 0;
        let mut attrs: Vec<NodeAttrDesc> =
            if has_table { self.attr_nodes[..node_count].iter().map(|s| *lock(s)).collect() } else { Vec::new() };
        let fixed = if self.multi_strides.is_empty() { self.attr_stride as u64 } else { 0 };
        let reserved = compact::align(HEADER_BYTES + node_count as u64 * NODE_DESC_BYTES);
        let mut pieces = compact::node_pieces(&descs, &attrs, fixed);
        let table_at = pieces.len();
        if has_table {
            pieces.push(compact::Piece { src: None, len: node_count as u64 * NODE_ATTR_BYTES });
        }
        let blob_at = pieces.len();
        for b in &self.blobs {
            pieces.push(compact::Piece { src: None, len: b.data.len() as u64 });
        }
        let dir_at = pieces.len();
        if !self.blobs.is_empty() {
            pieces.push(compact::Piece { src: None, len: self.blobs.len() as u64 * BLOB_ENTRY_BYTES });
        }
        // A freshly written file may be moved whole (up to 1 GiB): the head
        // slack is then closed even when no payload is small enough for it.
        let payload: u64 = pieces.iter().filter(|p| p.src.is_some()).map(|p| p.len).sum();
        let plan = compact::plan(reserved, &pieces, payload.min(1 << 30));
        compact::apply(&self.file, &self.path, &pieces, &plan)?;
        compact::set_node_offsets(&mut descs, &mut attrs, &pieces, &plan);

        if has_table {
            self.header.attr_table_offset = plan.dst[table_at];
            let mut at = Vec::with_capacity(node_count * NODE_ATTR_BYTES as usize);
            for a in &attrs {
                a.write_to(&mut at);
            }
            write_at(&self.file, &at, self.header.attr_table_offset)
                .map_err(|er| io(er, "attribute table", &self.path))?;
        }
        if !self.blobs.is_empty() {
            let mut dir = Vec::with_capacity(self.blobs.len() * BLOB_ENTRY_BYTES as usize);
            for (k, b) in self.blobs.iter().enumerate() {
                let off = if b.data.is_empty() { 0 } else { plan.dst[blob_at + k] };
                if !b.data.is_empty() {
                    write_at(&self.file, &b.data, off).map_err(|er| io(er, "metadata blob", &self.path))?;
                }
                BlobEntry { tag: b.tag, flags: b.flags, offset: off, size: b.data.len() as u64 }.write_to(&mut dir);
            }
            self.header.blob_dir_offset = plan.dst[dir_at];
            self.header.blob_count = self.blobs.len() as u32;
            write_at(&self.file, &dir, self.header.blob_dir_offset).map_err(|er| io(er, "blob directory", &self.path))?;
        }

        self.header.node_count = node_count as u32;
        write_at(&self.file, &self.header.to_bytes(), 0).map_err(|er| io(er, "header", &self.path))?;
        let mut table = Vec::with_capacity(node_count * NODE_DESC_BYTES as usize);
        for d in &descs {
            d.write_to(&mut table);
        }
        write_at(&self.file, &table, HEADER_BYTES).map_err(|er| io(er, "node table", &self.path))?;
        self.file.set_len(plan.end).map_err(|er| io(er, "the file length", &self.path))?;

        // Every byte accounted for: no overlap, nothing past the end.
        // (Structure only: a merge adds its source list afterwards.)
        let layout = compact::check_layout(&crate::reader::OocFile::open_structure(&self.path)?)?;
        let file_bytes = layout.file_bytes;
        Ok(WriteSummary { nodes: node_count as u64, points: self.header.total_points, file_bytes, unused_bytes: layout.unused })
    }
}

/// A Multi node ready for the file: points regrouped by source and the
/// attribute block (run table + runs), plus where each output point came from.
pub struct MultiNode {
    pub xyz: Vec<Point3f>,
    pub block: Vec<u8>,
    /// order[k] = index in the input of output point k.
    pub order: Vec<u32>,
}

/// Regroups a node's points by source (stable) and encodes its attribute
/// block as a run table followed by one run per source at that source's
/// stored stride. Input records are `in_stride` bytes, padded to the longest
/// source; with `has_index` their last 8 bytes are the source index.
pub fn encode_multi_node(
    idx: u32,
    xyz: &[Point3f],
    attr: &[u8],
    in_stride: usize,
    strides: &[u32],
    has_index: bool,
) -> Result<MultiNode> {
    let n = xyz.len();
    let ns = strides.len();
    if attr.len() != n * in_stride {
        return Err(format!("Node {idx}: attribute bytes do not match the point count"));
    }
    let id_of = |i: usize| u16::from_le_bytes([attr[i * in_stride], attr[i * in_stride + 1]]) as usize;
    let mut counts = vec![0usize; ns];
    for i in 0..n {
        let id = id_of(i);
        if id >= ns || xyz[i].pad as usize != id {
            return Err(format!("Node {idx}: point {i} has an invalid source id {id}"));
        }
        if strides[id] as usize > in_stride {
            return Err(format!("Node {idx}: source {id} record does not fit the padded record"));
        }
        counts[id] += 1;
    }
    let runs: Vec<usize> = (0..ns).filter(|&s| counts[s] > 0).collect();

    let header = RUN_HEADER_BYTES as usize + RUN_ENTRY_BYTES as usize * runs.len();
    let mut first_pt = vec![0usize; ns];
    let mut rec_at = vec![0usize; ns];
    let (mut pt, mut at) = (0usize, header);
    for &s in &runs {
        first_pt[s] = pt;
        rec_at[s] = at;
        pt += counts[s];
        at += counts[s] * strides[s] as usize;
    }
    let block_len = at;
    if block_len % 8 != 0 || (block_len / 8) as u64 > u32::MAX as u64 {
        return Err(format!("Node {idx}: attribute block too large ({block_len} B)"));
    }

    let mut block = vec![0u8; block_len];
    block[0..4].copy_from_slice(&(runs.len() as u32).to_le_bytes());
    for (r, &s) in runs.iter().enumerate() {
        let e = RUN_HEADER_BYTES as usize + RUN_ENTRY_BYTES as usize * r;
        block[e..e + 2].copy_from_slice(&(s as u16).to_le_bytes());
        block[e + 4..e + 8].copy_from_slice(&(counts[s] as u32).to_le_bytes());
    }
    let mut out_xyz = vec![Point3f::default(); n];
    let mut order = vec![0u32; n];
    let mut seen = vec![0usize; ns];
    for i in 0..n {
        let s = id_of(i);
        let k = seen[s];
        seen[s] += 1;
        out_xyz[first_pt[s] + k] = xyz[i];
        order[first_pt[s] + k] = i as u32;
        let m = strides[s] as usize;
        let body = if has_index { m - 8 } else { m };
        let src = &attr[i * in_stride..(i + 1) * in_stride];
        let dst = &mut block[rec_at[s] + k * m..rec_at[s] + (k + 1) * m];
        dst[..body].copy_from_slice(&src[..body]);
        if has_index {
            dst[body..].copy_from_slice(&src[in_stride - 8..]);
        }
    }
    Ok(MultiNode { xyz: out_xyz, block, order })
}

/// Adds blobs to a finished .ooc file — metadata only known once the build
/// is over (the merge's per-source point counts and bounding boxes). The
/// blobs and the directory are laid out again with the rest (compact.rs), so
/// the file stays as compact as the writer left it; a compact file has its
/// blob directory anywhere, not necessarily at the end.
pub fn append_blobs(path: &Path, blobs: &[OocBlob]) -> Result<()> {
    if blobs.is_empty() {
        return Ok(());
    }
    compact::add_blobs(path, blobs).map(|_| ())
}
