//! Reading an existing OOC1 file (any version): header, node table, attribute
//! table, blob directory and, for multi-source files, the source list — plus
//! the node payloads on request.
//!
//! The C++ viewer memory-maps the file; this reader uses positioned reads
//! instead (mapping a file is `unsafe` in Rust, and the importer only touches
//! the nodes it changes). Everything the file declares is checked before it
//! becomes an offset or a size: a damaged table is an error here, never an
//! out-of-bounds read.

use crate::ctx::Result;
use crate::format::*;
use serde_json::Value;
use std::fs::File;
use std::io;
use std::path::{Path, PathBuf};

#[cfg(unix)]
pub fn read_at(f: &File, buf: &mut [u8], off: u64) -> io::Result<()> {
    use std::os::unix::fs::FileExt;
    f.read_exact_at(buf, off)
}

#[cfg(windows)]
pub fn read_at(f: &File, mut buf: &mut [u8], mut off: u64) -> io::Result<()> {
    use std::os::windows::fs::FileExt;
    while !buf.is_empty() {
        let n = f.seek_read(buf, off)?;
        if n == 0 {
            return Err(io::Error::new(io::ErrorKind::UnexpectedEof, "read past end"));
        }
        buf = &mut buf[n..];
        off += n as u64;
    }
    Ok(())
}

/// One source of a multi-source file, as its SRCL entry describes it.
#[derive(Clone, Debug)]
pub struct SourceDesc {
    pub format: SourceFormat,
    pub schema: AttrSchema,
    /// The source's own record (no header, no index).
    pub own_stride: u32,
    /// Stored record in the file: header + own padded to 8 + index.
    pub record_stride: u32,
    pub canon_field_mask: u32,
    pub las_record_len: u32,
    pub las_point_format: u32,
    pub has_source_index: bool,
    pub point_count: u64,
    /// The SRCL entry verbatim, so fields this code does not interpret
    /// (path, sizes, boxes, …) survive a rewrite.
    pub json: Value,
}

pub struct OocFile {
    file: File,
    pub path: PathBuf,
    pub len: u64,
    pub version: u32,
    pub header: OocHeader,
    pub nodes: Vec<NodeDesc>,
    /// Empty when the file stores no attributes.
    pub attr_nodes: Vec<NodeAttrDesc>,
    pub blob_dir: Vec<BlobEntry>,
    /// Multi-source files only (empty otherwise).
    pub sources: Vec<SourceDesc>,
}

fn io_err(path: &Path, e: io::Error) -> String {
    format!("I/O error reading {}: {e}", path.display())
}

impl OocFile {
    pub fn open(path: &Path) -> Result<OocFile> {
        Self::open_with(path, true)
    }

    /// The file's structure only — header, tables, blob directory — without
    /// the multi-source list a file being written may not have yet.
    pub fn open_structure(path: &Path) -> Result<OocFile> {
        Self::open_with(path, false)
    }

    fn open_with(path: &Path, sources: bool) -> Result<OocFile> {
        let file = File::open(path).map_err(|e| format!("Cannot open {}: {e}", path.display()))?;
        let len = file.metadata().map_err(|e| io_err(path, e))?.len();
        let mut hb = vec![0u8; (HEADER_BYTES as usize).min(len as usize)];
        read_at(&file, &mut hb, 0).map_err(|e| io_err(path, e))?;
        let (header, version) = OocHeader::parse(&hb).map_err(|e| format!("{}: {e}", path.display()))?;
        let table_at = header_size_for_version(version).unwrap_or(HEADER_BYTES);

        let n = header.node_count as u64;
        if n == 0 {
            return Err(format!("{} contains no nodes", path.display()));
        }
        let table_bytes = n.checked_mul(NODE_DESC_BYTES).filter(|b| table_at + b <= len);
        let table_bytes = table_bytes.ok_or_else(|| format!("{} has a truncated node table", path.display()))?;
        let mut tb = vec![0u8; table_bytes as usize];
        read_at(&file, &mut tb, table_at).map_err(|e| io_err(path, e))?;
        let nodes: Vec<NodeDesc> =
            tb.chunks_exact(NODE_DESC_BYTES as usize).map(NodeDesc::from_bytes).collect();

        // Same checks as OocCloud::load: every payload inside the file, every
        // child index naming another node, and the root nobody's child.
        let mut parent = vec![-1i64; nodes.len()];
        for (i, nd) in nodes.iter().enumerate() {
            let bytes = nd.point_count as u64 * POINT_BYTES;
            if nd.point_count != 0 && (nd.data_offset > len || bytes > len - nd.data_offset) {
                return Err(format!("{} is truncated or corrupt (node {i})", path.display()));
            }
            for &c in &nd.child_idx {
                if c < 0 {
                    continue;
                }
                if c == 0 || c as u64 >= n || c as usize == i || parent[c as usize] >= 0 {
                    return Err(format!("{} has a corrupt node table (node {i})", path.display()));
                }
                parent[c as usize] = i as i64;
            }
        }

        let mut attr_nodes = Vec::new();
        if header.attr_table_offset != 0 && header.attr_stride != 0 {
            let bytes = n * NODE_ATTR_BYTES;
            if header.attr_table_offset.checked_add(bytes).is_none_or(|e| e > len) {
                return Err(format!("{} has a truncated attribute table", path.display()));
            }
            let mut ab = vec![0u8; bytes as usize];
            read_at(&file, &mut ab, header.attr_table_offset).map_err(|e| io_err(path, e))?;
            attr_nodes = ab.chunks_exact(NODE_ATTR_BYTES as usize).map(NodeAttrDesc::from_bytes).collect();
            for (i, (a, nd)) in attr_nodes.iter().zip(&nodes).enumerate() {
                if a.attr_count != nd.point_count {
                    return Err(format!("{}: node {i} attribute count disagrees with its points", path.display()));
                }
            }
        }

        let mut blob_dir = Vec::new();
        if header.blob_dir_offset != 0 && header.blob_count != 0 {
            let bytes = header.blob_count as u64 * BLOB_ENTRY_BYTES;
            if header.blob_dir_offset.checked_add(bytes).is_none_or(|e| e > len) {
                return Err(format!("{} has a truncated blob directory", path.display()));
            }
            let mut bb = vec![0u8; bytes as usize];
            read_at(&file, &mut bb, header.blob_dir_offset).map_err(|e| io_err(path, e))?;
            blob_dir = bb.chunks_exact(BLOB_ENTRY_BYTES as usize).map(BlobEntry::from_bytes).collect();
            for e in &blob_dir {
                if e.offset.checked_add(e.size).is_none_or(|end| end > len) || e.size > (1u64 << 31) {
                    return Err(format!("{} has a blob past its end", path.display()));
                }
            }
        }

        let mut f = OocFile { file, path: path.to_path_buf(), len, version, header, nodes, attr_nodes, blob_dir, sources: Vec::new() };
        if sources && f.is_multi() {
            f.sources = f.parse_source_list()?;
        }
        // Attribute blocks of every node must lie inside the file too.
        for i in 0..f.attr_nodes.len() {
            let a = f.attr_nodes[i];
            let bytes = f.attr_block_bytes(i as u32);
            if a.attr_count != 0 && a.attr_offset.checked_add(bytes).is_none_or(|e| e > len) {
                return Err(format!("{}: node {i} attribute block lies past the end", path.display()));
            }
        }
        Ok(f)
    }

    pub fn schema(&self) -> AttrSchema {
        if self.attr_nodes.is_empty() {
            return AttrSchema::None;
        }
        AttrSchema::from_u32(self.header.attr_schema).unwrap_or(AttrSchema::None)
    }
    pub fn is_multi(&self) -> bool {
        self.schema() == AttrSchema::Multi
    }
    pub fn has_source_index(&self) -> bool {
        self.schema() != AttrSchema::None && self.header.attr_flags & ATTR_FLAG_SOURCE_INDEX != 0
    }
    pub fn source_runs(&self) -> bool {
        self.header.attr_flags & ATTR_FLAG_SOURCE_RUNS != 0
    }
    /// The file's own record without the source index (single-source files).
    pub fn own_stride(&self) -> u32 {
        match self.schema() {
            AttrSchema::None => 0,
            _ => self.header.attr_stride - if self.has_source_index() { 8 } else { 0 },
        }
    }

    pub fn attr_block_bytes(&self, idx: u32) -> u64 {
        match self.attr_nodes.get(idx as usize) {
            None => 0,
            Some(a) if self.source_runs() => a.block_bytes8 as u64 * 8,
            Some(a) => a.attr_count as u64 * self.header.attr_stride as u64,
        }
    }

    pub fn read_points(&self, idx: u32) -> Result<Vec<Point3f>> {
        let nd = self.nodes.get(idx as usize).ok_or("node index out of range")?;
        let mut b = vec![0u8; nd.point_count as usize * POINT_BYTES as usize];
        if !b.is_empty() {
            read_at(&self.file, &mut b, nd.data_offset).map_err(|e| io_err(&self.path, e))?;
        }
        Ok(b.chunks_exact(POINT_BYTES as usize).map(Point3f::from_bytes).collect())
    }

    /// Raw bytes of a node's point payload (for copying it unchanged).
    pub fn read_raw(&self, off: u64, len: u64) -> Result<Vec<u8>> {
        if off.checked_add(len).is_none_or(|e| e > self.len) {
            return Err(format!("{}: read past the end", self.path.display()));
        }
        let mut b = vec![0u8; len as usize];
        if len > 0 {
            read_at(&self.file, &mut b, off).map_err(|e| io_err(&self.path, e))?;
        }
        Ok(b)
    }

    pub fn read_attr_block(&self, idx: u32) -> Result<Vec<u8>> {
        let Some(a) = self.attr_nodes.get(idx as usize) else { return Ok(Vec::new()) };
        self.read_raw(a.attr_offset, self.attr_block_bytes(idx))
    }

    /// For every point of node `idx`: (source id, offset of its record in
    /// `block`, stored record length). Single-source files report source 0
    /// and their fixed stride. Checks the run table like OocCloud::attrRecords.
    pub fn record_layout(&self, idx: u32, block: &[u8]) -> Result<Vec<(u16, usize, usize)>> {
        let n = self.nodes[idx as usize].point_count as usize;
        if self.attr_nodes.is_empty() {
            return Ok(vec![(0, 0, 0); n]);
        }
        if !self.source_runs() {
            let s = self.header.attr_stride as usize;
            if block.len() != n * s {
                return Err(format!("{}: node {idx} attribute block has the wrong size", self.path.display()));
            }
            return Ok((0..n).map(|i| (0u16, i * s, s)).collect());
        }
        let bad = || format!("{}: node {idx} has an inconsistent run table", self.path.display());
        let mut out = Vec::with_capacity(n);
        if n == 0 {
            return Ok(out);
        }
        if block.len() < 8 {
            return Err(bad());
        }
        let runs = u32::from_le_bytes([block[0], block[1], block[2], block[3]]) as usize;
        if runs == 0 || runs > self.sources.len() || 8 + 8 * runs > block.len() {
            return Err(bad());
        }
        let mut off = 8 + 8 * runs;
        let mut prev: i64 = -1;
        for k in 0..runs {
            let e = 8 + 8 * k;
            let src = u16::from_le_bytes([block[e], block[e + 1]]);
            let cnt = u32::from_le_bytes([block[e + 4], block[e + 5], block[e + 6], block[e + 7]]) as usize;
            if (src as i64) <= prev || src as usize >= self.sources.len() || cnt == 0 || cnt > n - out.len() {
                return Err(bad());
            }
            prev = src as i64;
            let stride = self.sources[src as usize].record_stride as usize;
            for _ in 0..cnt {
                out.push((src, off, stride));
                off += stride;
            }
        }
        if out.len() != n || off != block.len() {
            return Err(bad());
        }
        Ok(out)
    }

    pub fn blob_data(&self, e: &BlobEntry) -> Result<Vec<u8>> {
        self.read_raw(e.offset, e.size)
    }

    /// First blob with this tag and flags (OocCloud::blob).
    pub fn find_blob(&self, tag: u32, flags: u32) -> Option<Vec<u8>> {
        let e = self.blob_dir.iter().find(|e| e.tag == tag && e.flags == flags)?;
        self.blob_data(e).ok()
    }

    pub fn find_json(&self, tag: u32, flags: u32) -> Option<Value> {
        serde_json::from_slice(&self.find_blob(tag, flags)?).ok()
    }

    /// The file's own manifest entry naming its source file, if any.
    pub fn source_file_name(&self) -> String {
        self.find_json(tag::Manifest, 0)
            .and_then(|m| m.get("sourceFile").and_then(|v| v.as_str()).map(str::to_string))
            .unwrap_or_else(|| self.path.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default())
    }

    /// Same validation as OocCloud::parseSourceList.
    fn parse_source_list(&self) -> Result<Vec<SourceDesc>> {
        let bad = |why: &str| format!("{}: multi-source file with an unusable source list ({why})", self.path.display());
        let root = self.find_json(tag::SourceList, 0).ok_or_else(|| bad("no SRCL blob"))?;
        let arr = root.get("sources").and_then(|v| v.as_array()).ok_or_else(|| bad("no sources"))?;
        let record_bytes = root.get("sourceRecordBytes").and_then(|v| v.as_u64()).ok_or_else(|| bad("no record size"))? as u32;
        let idx = self.has_source_index();
        if !self.source_runs()
            || root.get("layout").and_then(|v| v.as_str()) != Some("sourceRuns")
            || root.get("sourceRecordOffset").and_then(|v| v.as_u64()) != Some(MULTI_RECORD_HEADER as u64)
            || MULTI_RECORD_HEADER + record_bytes + if idx { 8 } else { 0 } != self.header.attr_stride
        {
            return Err(bad("layout"));
        }
        if arr.is_empty() || arr.len() > MAX_SOURCES || (self.header.source_count != 0 && self.header.source_count as usize != arr.len()) {
            return Err(bad("source count"));
        }
        let u = |o: &Value, k: &str| o.get(k).and_then(|v| v.as_u64()).unwrap_or(0) as u32;
        let mut out = Vec::with_capacity(arr.len());
        for (i, o) in arr.iter().enumerate() {
            let schema = AttrSchema::from_u32(u(o, "schemaId")).ok_or_else(|| bad("schema"))?;
            let d = SourceDesc {
                format: SourceFormat::from_u32(u(o, "formatId")),
                schema,
                own_stride: u(o, "attrStride"),
                record_stride: u(o, "recordStride"),
                canon_field_mask: u(o, "canonFieldMask"),
                las_record_len: u(o, "lasRecordLen"),
                las_point_format: u(o, "lasPointFormat"),
                has_source_index: o.get("hasSourceIndex").and_then(|v| v.as_bool()).unwrap_or(false) && idx,
                point_count: o.get("pointCount").and_then(|v| v.as_f64()).unwrap_or(0.0) as u64,
                json: o.clone(),
            };
            if schema == AttrSchema::Multi
                || d.own_stride > record_bytes
                || d.record_stride != multi_source_stride(d.own_stride, idx)
                || (schema == AttrSchema::RawLas && d.las_record_len != d.own_stride)
            {
                return Err(bad(&format!("source {i} layout")));
            }
            out.push(d);
        }
        Ok(out)
    }
}
