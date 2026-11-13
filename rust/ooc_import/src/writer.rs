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

use crate::ctx::Result;
use crate::format::*;
use std::fs::{File, OpenOptions};
use std::io;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
use std::sync::{Mutex, MutexGuard};

#[cfg(unix)]
fn write_at(f: &File, buf: &[u8], off: u64) -> io::Result<()> {
    use std::os::unix::fs::FileExt;
    f.write_all_at(buf, off)
}

#[cfg(windows)]
fn write_at(f: &File, mut buf: &[u8], mut off: u64) -> io::Result<()> {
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

pub struct WriteSummary {
    pub nodes: u64,
    pub points: u64,
    pub file_bytes: u64,
}

pub struct OocWriter {
    file: File,
    path: PathBuf,
    header: OocHeader,
    blobs: Vec<OocBlob>,
    attr_stride: u32,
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
        let stride = self.attr_stride as u64;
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
        let n = xyz.len();
        let in_stride = self.attr_stride as usize;
        let has_index = self.header.attr_flags & ATTR_FLAG_SOURCE_INDEX != 0;
        let strides = &self.multi_strides;
        let ns = strides.len();

        let id_of = |i: usize| u16::from_le_bytes([attr[i * in_stride], attr[i * in_stride + 1]]) as usize;
        let mut counts = vec![0usize; ns];
        for i in 0..n {
            let id = id_of(i);
            if id >= ns || xyz[i].pad as usize != id {
                return Err(format!("Node {idx}: point {i} has an invalid source id {id}"));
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
        let mut seen = vec![0usize; ns];
        for i in 0..n {
            let s = id_of(i);
            let k = seen[s];
            seen[s] += 1;
            out_xyz[first_pt[s] + k] = xyz[i];
            let m = strides[s] as usize;
            let body = if has_index { m - 8 } else { m };
            let src = &attr[i * in_stride..(i + 1) * in_stride];
            let dst = &mut block[rec_at[s] + k * m..rec_at[s] + (k + 1) * m];
            dst[..body].copy_from_slice(&src[..body]);
            if has_index {
                dst[body..].copy_from_slice(&src[in_stride - 8..]);
            }
        }

        let pt_bytes = n as u64 * POINT_BYTES;
        let pt_off = self.point_cursor.fetch_add(pt_bytes, Ordering::Relaxed);
        if pt_off + pt_bytes > self.point_region_end {
            return Err("More points written than the file declares (point region overflow)".into());
        }
        let mut buf = Vec::new();
        points_to_bytes(&out_xyz, &mut buf);
        write_at(&self.file, &buf, pt_off).map_err(|e| format!("I/O error writing {}: {e}", self.path.display()))?;

        let a_off = self.attr_cursor.fetch_add(block_len as u64, Ordering::Relaxed);
        if a_off + block_len as u64 > self.attr_region_end {
            return Err("Attribute region overflow".into());
        }
        write_at(&self.file, &block, a_off).map_err(|e| format!("I/O error writing {}: {e}", self.path.display()))?;

        self.update_node(idx, |nd| {
            nd.data_offset = pt_off;
            nd.point_count = n as u32;
        })?;
        let slot = self.attr_nodes.get(idx as usize).ok_or("Node index out of range")?;
        *lock(slot) = NodeAttrDesc { attr_offset: a_off, attr_count: n as u32, block_bytes8: (block_len / 8) as u32 };
        Ok(())
    }

    /// Blob payload + directory, then header and index tables over the
    /// reserved region (finalizeOutput).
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

        let mut cursor = self.attr_region_end;
        let mut dir = Vec::with_capacity(self.blobs.len());
        for b in &self.blobs {
            let e = BlobEntry { tag: b.tag, flags: b.flags, offset: cursor, size: b.data.len() as u64 };
            if e.size > 0 {
                write_at(&self.file, &b.data, cursor).map_err(|er| io(er, "metadata blob", &self.path))?;
            }
            cursor += e.size;
            cursor = (cursor + 7) & !7u64;
            dir.push(e);
        }
        if !dir.is_empty() {
            self.header.blob_dir_offset = cursor;
            self.header.blob_count = dir.len() as u32;
            let mut bytes = Vec::with_capacity(dir.len() * BLOB_ENTRY_BYTES as usize);
            for e in &dir {
                e.write_to(&mut bytes);
            }
            write_at(&self.file, &bytes, cursor).map_err(|er| io(er, "blob directory", &self.path))?;
        }

        self.header.node_count = node_count as u32;
        write_at(&self.file, &self.header.to_bytes(), 0).map_err(|er| io(er, "header", &self.path))?;

        let mut table = Vec::with_capacity(node_count * NODE_DESC_BYTES as usize);
        for slot in &self.nodes[..node_count] {
            lock(slot).write_to(&mut table);
        }
        write_at(&self.file, &table, HEADER_BYTES).map_err(|er| io(er, "node table", &self.path))?;

        if self.header.attr_table_offset != 0 {
            let mut at = Vec::with_capacity(node_count * NODE_ATTR_BYTES as usize);
            for slot in &self.attr_nodes[..node_count] {
                lock(slot).write_to(&mut at);
            }
            write_at(&self.file, &at, self.header.attr_table_offset)
                .map_err(|er| io(er, "attribute table", &self.path))?;
        }
        let file_bytes = self.file.metadata().map(|m| m.len()).unwrap_or(0);
        Ok(WriteSummary { nodes: node_count as u64, points: self.header.total_points, file_bytes })
    }
}

/// Appends blobs to a finished .ooc file: the new payloads go where the blob
/// directory was, followed by the old directory entries plus the new ones,
/// and the header's directory offset and count are patched in place.
///
/// For metadata only known once the build is over (the merge's per-source
/// point counts and bounding boxes). Everything before the old directory is
/// left untouched, so a failure here leaves the points and the tree intact.
pub fn append_blobs(path: &Path, blobs: &[OocBlob]) -> Result<()> {
    use std::io::Read;
    if blobs.is_empty() {
        return Ok(());
    }
    let io = |e: io::Error| format!("I/O error appending metadata to {}: {e}", path.display());
    let mut f = OpenOptions::new().read(true).write(true).open(path).map_err(io)?;
    let len = f.metadata().map_err(io)?.len();
    let mut hdr = [0u8; HEADER_BYTES as usize];
    f.read_exact(&mut hdr).map_err(io)?;
    let u32_at = |o: usize| u32::from_le_bytes([hdr[o], hdr[o + 1], hdr[o + 2], hdr[o + 3]]);
    let u64_at = |o: usize| {
        let mut b = [0u8; 8];
        b.copy_from_slice(&hdr[o..o + 8]);
        u64::from_le_bytes(b)
    };
    if u32_at(0) != OOC_MAGIC || u32_at(4) != OOC_VERSION {
        return Err(format!("{} is not an OOC1 v3 file", path.display()));
    }
    const DIR_OFFSET_AT: usize = 104;
    const DIR_COUNT_AT: usize = 112;
    let old_off = u64_at(DIR_OFFSET_AT);
    let old_count = u32_at(DIR_COUNT_AT) as u64;

    let mut dir = Vec::new();
    let mut cursor = if old_off != 0 && old_count != 0 {
        let bytes = old_count * BLOB_ENTRY_BYTES;
        if old_off.checked_add(bytes).map_or(true, |end| end > len) {
            return Err(format!("{} has a blob directory past its end", path.display()));
        }
        dir.resize(bytes as usize, 0u8);
        use std::io::{Seek, SeekFrom};
        f.seek(SeekFrom::Start(old_off)).map_err(io)?;
        f.read_exact(&mut dir).map_err(io)?;
        old_off
    } else {
        (len + 7) & !7u64
    };

    for b in blobs {
        let e = BlobEntry { tag: b.tag, flags: b.flags, offset: cursor, size: b.data.len() as u64 };
        if e.size > 0 {
            write_at(&f, &b.data, cursor).map_err(io)?;
        }
        cursor = (cursor + e.size + 7) & !7u64;
        e.write_to(&mut dir);
    }
    write_at(&f, &dir, cursor).map_err(io)?;
    f.set_len(cursor + dir.len() as u64).map_err(io)?;

    let count = (dir.len() as u64 / BLOB_ENTRY_BYTES) as u32;
    write_at(&f, &cursor.to_le_bytes(), DIR_OFFSET_AT as u64).map_err(io)?;
    write_at(&f, &count.to_le_bytes(), DIR_COUNT_AT as u64).map_err(io)?;
    Ok(())
}
