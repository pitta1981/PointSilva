//! Adding already-registered data to an existing OOC1 file without
//! rebuilding it.
//!
//! The new points — LAS, E57, or the contents of another .ooc — are taken in
//! world coordinates as they are (no registration is applied), expressed in
//! the target's local frame, and inserted into the target's octree. Only the
//! nodes whose content changes are rewritten; every other node keeps its
//! payload where it is, byte for byte.
//!
//! ## Keeping the tree a tree of uniform samples
//!
//! Every internal node holds a uniform random sample of the points of its
//! subtree; the LOD relies on that. When points arrive in a subtree its
//! nodes' samples must change too, and doing that exactly would push points
//! into every corner of the tree. Instead:
//!
//!   • a node whose subtree receives NEW points redraws its sample over old
//!     and new points together — the old part drawn from its current sample
//!     plus whatever its parent handed down, in proportion to old vs new
//!     counts — and passes the rest down;
//!
//!   • a subtree that receives only old points handed down by its parent
//!     ("displaced": the parent's sample now has fewer points in its region)
//!     takes them into its root node. Its root's sample was uniform over the
//!     subtree, the displaced points are a uniform subset of the same points,
//!     so the union is again a uniform sample, just larger — and the rest of
//!     that subtree stays untouched. Past 1.5 × the nominal sample the root
//!     passes the surplus further down instead.
//!
//!   • a leaf that overflows becomes the root of a fresh subtree built by the
//!     regular TreeBuilder (exactly as an import would build it);
//!
//!   • new points outside the root box grow the tree upwards: new roots twice
//!     the size, the old root becoming one of their octants. Their samples
//!     are pulled up from below, proportionally to subtree sizes.
//!
//! ## The file
//!
//! The target is cloned (copy-on-write on APFS / btrfs / XFS, so the clone
//! costs no data copy), the rewritten nodes are appended to the clone, the
//! index tables, blobs and header are rewritten, and the clone is renamed
//! over the target only once it is complete and synced. A failure at any
//! point leaves the original untouched.
//!
//! The old payloads of rewritten nodes are obsolete: the tree references only
//! their new versions. Before the commit they are compacted away
//! (compact.rs): payloads from the end of the file move into the gaps and the
//! file is cut short, so the cost is bounded by the obsolete bytes, not by
//! the size of the file. Only gaps too small for any payload stay.
//!
//! The result is always a multi-source file (schema Multi): an existing
//! single-source file becomes source 0 — which needs its attribute blocks
//! rewritten once, with the 8-byte record header, though its points stay
//! where they are — and each new file becomes a new source.
//!
//! ## Sidecars
//!
//! `.ooc1mask` (hidden points, labels) is carried over point by point: while
//! nodes are rewritten every point remembers where it was, and the flags
//! follow it. `.ooc1stats` and `.dens` are caches derived from the points and
//! are deleted (recomputed on next use). `.ooc1sources` is keyed by source id
//! and name, which the append never changes, so it stays valid.

use crate::bigset::{Big, Bucket, SpillDir};
use crate::compact::{self, Piece};
use crate::ctx::{json_blob, now_iso_utc, Ctx, Result};
use crate::format::*;
use crate::import::{kind_of, peek_bbox, probe, read};
use crate::mask::{sidecar_path, write_atomic, PointMask};
use crate::merge::{float_resolution, format_name, schema_name};
use crate::merge::MergeRequest;
use crate::meta::{attr_schema_json, IMPORTED_BY};
use crate::import::{should_use_streaming, ImportSummary, Mode};
use crate::streaming::{build_streaming, StreamingInput};
use crate::octree::{self, TreeBuilder};
use crate::reader::OocFile;
use crate::rigid::{move_e57_images, move_e57_scans, replace_las_crs, LasRequant, Rigid};
use crate::rng::{draw_sorted_sample, node_sample_rng, Mt19937_64};
use crate::writer::{encode_multi_node, write_at, NodeSink};
use rayon::prelude::*;
use serde_json::{json, Value};
use std::collections::{BTreeMap, HashMap, HashSet};
use std::fs::{File, OpenOptions};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Mutex, MutexGuard};

pub struct AppendRequest {
    /// The existing .ooc the data goes into.
    pub target: PathBuf,
    /// LAS / E57 / OOC1 files with the points to add, already registered.
    pub srcs: Vec<PathBuf>,
    /// None: replace the target (atomically). Some: write the result there and
    /// leave the target as it is.
    pub output: Option<PathBuf>,
    /// A rigid transformation (row-major 4×4, world → world) applied to every
    /// added point before it is inserted: data aligned interactively rather
    /// than registered beforehand. The archived source records follow it
    /// (see rigid.rs), so an export gives the aligned data.
    pub transform: Option<[f64; 16]>,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct AppendSummary {
    pub points_added: u64,
    pub points_total: u64,
    pub nodes_total: u64,
    /// Nodes of the original tree whose points changed.
    pub nodes_rewritten: u64,
    pub nodes_added: u64,
    pub sources_total: u32,
    pub file_bytes: u64,
    /// Bytes of the result no piece uses (verified on the finished file):
    /// alignment padding and gaps no payload fits in.
    pub dead_bytes: u64,
    /// Obsolete bytes (old payloads of rewritten nodes, old index) removed
    /// from the file.
    pub obsolete_removed: u64,
    /// Payload bytes moved to fill the gaps.
    pub moved_bytes: u64,
    /// The .ooc1mask sidecar was carried over to the new layout.
    pub mask_carried: bool,
}

const NO_PROV: u64 = u64::MAX;
const NO_ORIG: u32 = u32::MAX;

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

/// Layout of a record while points are moved around: the Multi record padded
/// to the longest source (`l` bytes), the source index when the file stores
/// one, and 8 bytes of provenance — (original node << 32 | point) for points
/// already in the file, NO_PROV for new ones — that never reach the file.
#[derive(Clone, Copy, Debug)]
struct Lay {
    l: usize,
    has_index: bool,
    w: usize,
}

impl Lay {
    fn new(record_bytes: u32, has_index: bool) -> Lay {
        let l = (MULTI_RECORD_HEADER + record_bytes) as usize;
        Lay { l, has_index, w: l + if has_index { 8 } else { 0 } + 8 }
    }
    /// The record as the writer takes it (without the provenance).
    fn enc_stride(&self) -> usize {
        self.w - 8
    }
}

// ── Sources ──────────────────────────────────────────────────────────────────

/// One source of the result, existing or new.
struct SrcEntry {
    name: String,
    schema: AttrSchema,
    /// The source's own record (no header, no index).
    own: u32,
    /// The stored index is the point's position in its source file (rather
    /// than a placeholder counter).
    real_index: bool,
    /// SRCL entry; id / strides / index fields are filled in at the end.
    json: Value,
    /// Entry of the ATSC "sources" list.
    atsc: Value,
    /// Blobs of this source with their OWN flags (the low 16 bits); the
    /// source id goes into the high half when the file is written.
    blobs: Vec<OocBlob>,
}

impl SrcEntry {
    fn wkt(&self) -> Option<&[u8]> {
        self.blobs.iter().find(|b| b.tag == tag::Wkt && b.flags == 0).map(|b| b.data.as_slice())
    }
}

fn world3(v: [f32; 3], o: [f64; 3]) -> Value {
    json!([v[0] as f64 + o[0], v[1] as f64 + o[1], v[2] as f64 + o[2]])
}

fn info_for_schema(format: SourceFormat, schema: AttrSchema, own: u32, canon: u32, las_len: u32, las_fmt: u32, idx: bool) -> SourceInfo {
    SourceInfo {
        format,
        schema,
        attr_stride: own,
        canon_field_mask: canon,
        las_record_len: las_len,
        las_point_format: las_fmt,
        store_source_index: idx,
        ..Default::default()
    }
}

/// The sources an existing .ooc contributes: itself (single-source file) or
/// the sources it lists (multi-source file).
fn sources_of_file(f: &OocFile) -> Result<Vec<SrcEntry>> {
    let mut out = Vec::new();
    if f.is_multi() {
        let atsc = f.find_json(tag::AttrSchema, 0);
        for (sid, d) in f.sources.iter().enumerate() {
            let hi = (sid as u32 + 1) << 16;
            let mut blobs = Vec::new();
            for e in &f.blob_dir {
                if e.flags & 0xFFFF_0000 == hi {
                    blobs.push(OocBlob { tag: e.tag, flags: e.flags & 0xFFFF, data: f.blob_data(e)? });
                }
            }
            let atsc_entry = atsc
                .as_ref()
                .and_then(|a| a.get("sources"))
                .and_then(|s| s.get(sid))
                .cloned()
                .unwrap_or_else(|| {
                    attr_schema_json(&info_for_schema(
                        d.format,
                        d.schema,
                        d.own_stride,
                        d.canon_field_mask,
                        d.las_record_len,
                        d.las_point_format,
                        d.has_source_index,
                    ))
                });
            out.push(SrcEntry {
                name: d.json.get("file").and_then(|v| v.as_str()).unwrap_or("").to_string(),
                schema: d.schema,
                own: d.own_stride,
                real_index: d.has_source_index,
                json: d.json.clone(),
                atsc: atsc_entry,
                blobs,
            });
        }
        return Ok(out);
    }

    let h = &f.header;
    let schema = f.schema();
    let own = f.own_stride();
    let format = SourceFormat::from_u32(h.source_format);
    let mut blobs = Vec::new();
    for e in &f.blob_dir {
        if e.flags > 0xFFFF {
            return Err(format!("{}: blob sub-index {} too large to merge", f.path.display(), e.flags));
        }
        blobs.push(OocBlob { tag: e.tag, flags: e.flags, data: f.blob_data(e)? });
    }
    let manifest = f.find_json(tag::Manifest, 0);
    let source_bytes = manifest
        .as_ref()
        .and_then(|m| m.get("sourceBytes"))
        .and_then(|v| v.as_str().and_then(|s| s.parse::<u64>().ok()).or_else(|| v.as_u64()))
        .unwrap_or(0);
    let name = f.source_file_name();
    let has_crs = blobs.iter().any(|b| b.tag == tag::Wkt && b.flags == 0 && !b.data.is_empty());
    let idx = f.has_source_index();
    let atsc = f.find_json(tag::AttrSchema, 0).unwrap_or_else(|| {
        attr_schema_json(&info_for_schema(format, schema, own, h.canon_field_mask, h.source_point_rec_len, h.source_point_format, idx))
    });
    let json = json!({
        "file": name,
        "path": "",
        "sourceBytes": source_bytes,
        "format": format_name(format),
        "formatId": format as u32,
        "schema": schema_name(schema),
        "schemaId": schema as u32,
        "attrStride": own,
        "canonFieldMask": if schema == AttrSchema::CanonicalE57 { h.canon_field_mask } else { 0 },
        "lasRecordLen": if schema == AttrSchema::RawLas { h.source_point_rec_len } else { 0 },
        "lasPointFormat": if schema == AttrSchema::RawLas { h.source_point_format } else { 0 },
        "hasCrs": has_crs,
        "ownOrigin": h.origin.to_vec(),
        "pointCount": h.total_points,
        "bboxMin": world3(h.global_bmin, h.origin),
        "bboxMax": world3(h.global_bmax, h.origin),
    });
    out.push(SrcEntry { name, schema, own, real_index: idx, json, atsc, blobs });
    Ok(out)
}

/// Rebuild one tree over all OOC inputs, preserving their source records and metadata.
pub(crate) fn rebuild_ooc_merge(req: &MergeRequest, ctx: &Ctx) -> Result<ImportSummary> {
    ctx.phase("probe sources");
    let mask_out = sidecar_path(&req.dst, ".ooc1mask");
    if mask_out.try_exists().map_err(|e| format!("Cannot check {}: {e}", mask_out.display()))? {
        return Err(format!("Destination mask already exists: {}", mask_out.display()));
    }
    let mut files = Vec::new();
    let mut masks = Vec::new();
    let mut entries = Vec::new();
    let mut bases = Vec::new();
    let mut wmin = [f64::INFINITY; 3];
    let mut wmax = [f64::NEG_INFINITY; 3];
    let mut points = 0i64;
    let mut has_index = false;
    for path in &req.srcs {
        ctx.check_cancel()?;
        let f = OocFile::open(path)?;
        masks.push(PointMask::load(
            &sidecar_path(path, ".ooc1mask"),
            &f.nodes.iter().map(|n| n.point_count).collect::<Vec<_>>(),
        )?);
        bases.push(entries.len());
        entries.extend(sources_of_file(&f)?);
        if entries.len() > MAX_SOURCES {
            return Err(format!("Too many sources: {} (maximum {MAX_SOURCES})", entries.len()));
        }
        points = points.checked_add(i64::try_from(f.header.total_points).map_err(|_| "Too many points")?)
            .ok_or("Too many points")?;
        has_index |= f.has_source_index();
        for k in 0..3 {
            let a = f.header.global_bmin[k] as f64 + f.header.origin[k];
            let b = f.header.global_bmax[k] as f64 + f.header.origin[k];
            if !a.is_finite() || !b.is_finite() || a > b {
                return Err(format!("{} has an invalid bounding box", path.display()));
            }
            wmin[k] = wmin[k].min(a);
            wmax[k] = wmax[k].max(b);
        }
        files.push(f);
    }
    if points == 0 { return Err("The sources contain no points".into()); }
    let (labels, label_maps) = crate::mask::merge_labels(&masks)?;
    let mask_collector = masks.iter().any(Option::is_some)
        .then(|| std::sync::Arc::new(crate::mask::MaskCollector::new(labels)));
    let origin = std::array::from_fn(|k| (wmin[k] + wmax[k]) * 0.5);
    let bmin = std::array::from_fn(|k| (wmin[k] - origin[k]) as f32);
    let bmax = std::array::from_fn(|k| (wmax[k] - origin[k]) as f32);
    let extent = std::array::from_fn(|k| wmax[k] - wmin[k]);
    if float_resolution(extent) > 0.001 {
        ctx.warn("The merged extent loses millimetre render precision; verify the coordinate systems");
    }
    let record_bytes = entries.iter().map(|e| (e.own + 7) & !7).max().unwrap_or(0);
    let strides: Vec<u32> = entries.iter().map(|e| multi_source_stride(e.own, has_index)).collect();
    let mut info = SourceInfo {
        format: SourceFormat::Multi,
        schema: AttrSchema::Multi,
        attr_stride: MULTI_RECORD_HEADER + record_bytes,
        store_source_index: has_index,
        origin,
        source_count: entries.len() as u32,
        multi_strides: strides.clone(),
        mask_collector: mask_collector.clone(),
        ..Default::default()
    };
    let wkts: Vec<&[u8]> = entries.iter().filter_map(|e| e.wkt()).filter(|w| !w.is_empty()).collect();
    if let Some(first) = wkts.first() {
        if wkts.iter().all(|w| w == first) {
            info.blobs.push(OocBlob { tag: tag::Wkt, flags: 0, data: first.to_vec() });
        } else {
            ctx.warn("The sources declare different coordinate systems; no reprojection is performed");
        }
    }
    info.blobs.push(OocBlob { tag: tag::Manifest, flags: 0, data: json_blob(&json!({
        "sourceFormat": "multi", "sourceCount": entries.len(),
        "sourceFiles": entries.iter().map(|e| &e.name).collect::<Vec<_>>(),
        "importedAt": now_iso_utc(), "importedBy": IMPORTED_BY,
    })) });
    let mut schema = attr_schema_json(&info);
    schema["sources"] = Value::Array(entries.iter().map(|e| e.atsc.clone()).collect());
    info.blobs.push(OocBlob { tag: tag::AttrSchema, flags: 0, data: json_blob(&schema) });
    for (id, e) in entries.iter().enumerate() {
        for b in &e.blobs {
            info.blobs.push(OocBlob { tag: b.tag, flags: source_blob_flags(id, b.flags), data: b.data.clone() });
        }
    }
    let list: Vec<Value> = entries.iter().enumerate().map(|(id, e)| {
        let mut j = e.json.clone();
        j["id"] = json!(id);
        j["recordStride"] = json!(strides[id]);
        j["sourceIndexOffset"] = json!(if has_index { strides[id] as i64 - 8 } else { -1 });
        j["hasSourceIndex"] = json!(has_index && e.real_index && e.schema != AttrSchema::None);
        j
    }).collect();
    let srcl = OocBlob { tag: tag::SourceList, flags: 0, data: json_blob(&json!({
        "version": 1, "layout": "sourceRuns", "sourceCount": entries.len(),
        "sourceIdOffset": 0, "sourceIdBytes": 2, "sourceRecordOffset": MULTI_RECORD_HEADER,
        "sourceRecordBytes": record_bytes, "renderPadIsSourceId": true,
        "origin": origin.to_vec(), "sources": list,
    })) };
    let stored_stride = info.attr_record_stride() as usize;
    let stride = info.build_record_stride() as usize;
    let mut reader = |cb: &mut dyn FnMut(PointSet, i64) -> Result<()>| -> Result<()> {
        let mut done = 0i64;
        for (file_id, (f, &base)) in files.iter().zip(&bases).enumerate() {
            for node in 0..f.nodes.len() as u32 {
                ctx.check_cancel()?;
                let pts = f.read_points(node)?;
                if pts.is_empty() { continue; }
                let block = f.read_attr_block(node)?;
                let layouts = f.record_layout(node, &block)?;
                let mut batch = PointSet::with_stride(stride as u32);
                batch.reserve(pts.len());
                batch.attr.resize(pts.len() * stride, 0);
                let flags = masks[file_id].as_ref().and_then(|m| m.flags(node));
                for (i, (mut p, (sid, off, len))) in pts.into_iter().zip(layouts).enumerate() {
                    let id = base + sid as usize;
                    let own = entries[id].own as usize;
                    let own_at = off + if f.is_multi() { MULTI_RECORD_HEADER as usize } else { 0 };
                    let rec = &mut batch.attr[i * stride..(i + 1) * stride];
                    rec[..2].copy_from_slice(&(id as u16).to_le_bytes());
                    if own > 0 { rec[8..8 + own].copy_from_slice(&block[own_at..own_at + own]); }
                    if has_index && f.has_source_index() {
                        rec[stored_stride - 8..stored_stride].copy_from_slice(&block[off + len - 8..off + len]);
                    }
                    if mask_collector.is_some() {
                        let flag = flags.map_or(0, |f| f[i]);
                        rec[stored_stride] = if flag & 2 != 0 {
                            (flag & 3) | (label_maps[file_id][(flag >> 2) as usize] << 2)
                        } else { flag };
                    }
                    p.x = (p.x as f64 + f.header.origin[0] - origin[0]) as f32;
                    p.y = (p.y as f64 + f.header.origin[1] - origin[1]) as f32;
                    p.z = (p.z as f64 + f.header.origin[2] - origin[2]) as f32;
                    p.pad = id as u8;
                    batch.xyz.push(p);
                }
                done += batch.len() as i64;
                cb(batch, points)?;
                ctx.progress(done.min(points), points)?;
            }
        }
        if done != points { return Err(format!("Input point count mismatch: expected {points}, read {done}")); }
        Ok(())
    };
    let streaming = match req.mode {
        Mode::Streaming => true,
        Mode::InMemory => false,
        Mode::Auto => should_use_streaming(
            &BboxInfo { valid: true, estimated_points: points, ..Default::default() },
            16 + stride as u32, ctx.available_memory),
    };
    let parent = req.dst.parent().filter(|p| !p.as_os_str().is_empty()).unwrap_or(Path::new("."));
    let temp = tempfile::Builder::new().prefix(".ooc-merge-").tempfile_in(parent)
        .map_err(|e| format!("Cannot create temporary output in {}: {e}", parent.display()))?;
    let temp_path = temp.path();
    let summary = if streaming {
        build_streaming(temp_path, bmin, bmax,
            StreamingInput { reader: &mut reader, decoder: None, prescan: None },
            &req.params, &info, ctx)?
    } else {
        ctx.phase("read");
        let mut all = PointSet::with_stride(stride as u32);
        reader(&mut |batch, _| { all.extend(batch); Ok(()) })?;
        octree::build(temp_path, all, &req.params, &info, ctx)?
    };
    crate::writer::append_blobs(temp_path, &[srcl])?;
    let file_bytes = std::fs::metadata(temp_path).map_err(|e| format!("Cannot stat output: {e}"))?.len();
    temp.as_file().sync_all().map_err(|e| format!("Cannot sync merged output: {e}"))?;
    let mut temp_mask = if let Some(mask) = &mask_collector {
        let mut file = tempfile::Builder::new().prefix(".ooc-merge-mask-").tempfile_in(parent)
            .map_err(|e| format!("Cannot create temporary mask in {}: {e}", parent.display()))?;
        mask.write_to(&mut file, summary.nodes as u32)
            .and_then(|_| file.as_file().sync_all())
            .map_err(|e| format!("Cannot write merged mask: {e}"))?;
        Some(file)
    } else { None };
    ctx.check_cancel()?;
    if let Some(file) = temp_mask.take() {
        file.persist_noclobber(&mask_out)
            .map_err(|e| format!("Cannot install merged mask {}: {}", mask_out.display(), e.error))?;
    }
    if let Err(e) = temp.persist(&req.dst) {
        if mask_collector.is_some() {
            std::fs::remove_file(&mask_out)
                .map_err(|cleanup| format!("Cannot install output: {}; cannot remove {}: {cleanup}", e.error, mask_out.display()))?;
        }
        return Err(format!("Cannot install output {}: {}", req.dst.display(), e.error));
    }
    Ok(ImportSummary { points: summary.points, nodes: summary.nodes, file_bytes, streaming })
}

#[derive(Clone, Copy)]
struct Stats {
    count: u64,
    lmin: [f32; 3],
    lmax: [f32; 3],
}

impl Default for Stats {
    fn default() -> Self {
        Stats { count: 0, lmin: [f32::INFINITY; 3], lmax: [f32::NEG_INFINITY; 3] }
    }
}

impl Stats {
    fn add(&mut self, p: &Point3f) {
        let v = [p.x, p.y, p.z];
        for k in 0..3 {
            if v[k] < self.lmin[k] {
                self.lmin[k] = v[k];
            }
            if self.lmax[k] < v[k] {
                self.lmax[k] = v[k];
            }
        }
        self.count += 1;
    }
}

/// How the points (and archived records) of one moved source are placed.
struct Moved {
    t: Rigid,
    /// LAS sources: their records' coordinates are rewritten.
    las: Option<LasRequant>,
}

impl Moved {
    fn new(t: Rigid, schema: AttrSchema, blobs: &[OocBlob], name: &str) -> Result<Moved> {
        let las = if schema == AttrSchema::RawLas {
            let h = blobs
                .iter()
                .find(|b| b.tag == tag::LasHeader && b.flags == 0)
                .ok_or_else(|| format!("{name}: no archived LAS header to move with the data"))?;
            Some(LasRequant::new(&h.data, t).map_err(|e| format!("{name}: {e}"))?)
        } else {
            None
        };
        Ok(Moved { t, las })
    }

    /// Moves one point (local to `from`) into the target frame (`to`); a LAS
    /// record (`rec`, the source's own record) is rewritten and the point
    /// taken from it, so render and archive agree.
    fn place(&self, p: &mut Point3f, from: [f64; 3], to: [f64; 3], rec: &mut [u8]) -> Result<()> {
        let w = match &self.las {
            Some(q) if rec.len() >= 12 => q.apply(rec)?,
            _ => self.t.apply([p.x as f64 + from[0], p.y as f64 + from[1], p.z as f64 + from[2]]),
        };
        p.x = (w[0] - to[0]) as f32;
        p.y = (w[1] - to[1]) as f32;
        p.z = (w[2] - to[2]) as f32;
        Ok(())
    }
}

/// A new LAS / E57 source, read in the target's frame into work records.
fn read_las_e57(
    path: &Path,
    info: &SourceInfo,
    sid: u16,
    origin: [f64; 3],
    xf: Option<&Moved>,
    lay: Lay,
    ctx: &Ctx,
    bucket: &mut Bucket,
    st: &mut Stats,
    done: &mut i64,
    total: i64,
) -> Result<()> {
    let mut info = info.clone();
    // Moved data is read in its own frame (full float precision there) and
    // transformed in double.
    let src_origin = info.origin;
    info.read_origin = Some(if xf.is_some() { src_origin } else { origin });
    let sub_stride = info.attr_record_stride() as usize;
    let own = if info.schema == AttrSchema::None { 0 } else { info.attr_stride as usize };
    let sub_has_index = info.store_source_index && info.schema != AttrSchema::None;
    let w = lay.w;
    let mut counter = 0u64;
    read(path, &info, ctx, &mut |batch: PointSet, _| {
        if batch.stride as usize != sub_stride || !batch.is_consistent() {
            return Err(format!("Reader for {} emitted attribute records of the wrong size", path.display()));
        }
        let n = batch.len();
        let out = &mut bucket.mem;
        out.xyz.try_reserve(n).map_err(|_| "Out of memory while reading".to_string())?;
        out.attr.try_reserve(n * w).map_err(|_| "Out of memory while reading".to_string())?;
        let at = out.attr.len();
        out.attr.resize(at + n * w, 0);
        let sub = &batch.attr;
        out.attr[at..].par_chunks_exact_mut(w).enumerate().for_each(|(i, rec)| {
            rec[0..2].copy_from_slice(&sid.to_le_bytes());
            if own != 0 {
                rec[8..8 + own].copy_from_slice(&sub[i * sub_stride..i * sub_stride + own]);
            }
            if lay.has_index {
                let ix = if sub_has_index {
                    let mut b = [0u8; 8];
                    b.copy_from_slice(&sub[i * sub_stride + own..i * sub_stride + own + 8]);
                    b
                } else {
                    (counter + i as u64).to_le_bytes()
                };
                rec[lay.l..lay.l + 8].copy_from_slice(&ix);
            }
            rec[w - 8..].copy_from_slice(&NO_PROV.to_le_bytes());
        });
        for (i, mut p) in batch.xyz.into_iter().enumerate() {
            if let Some(m) = xf {
                let rec = &mut out.attr[at + i * w + 8..at + i * w + 8 + own];
                m.place(&mut p, src_origin, origin, rec)?;
            }
            p.pad = sid as u8;
            st.add(&p);
            out.xyz.push(p);
        }
        counter += n as u64;
        *done += n as i64;
        bucket.spill_if_full()?;
        ctx.progress((*done).min(total.max(*done)), total.max(*done))
    })
}

/// The points of another .ooc, with its source ids moved to start at `base`
/// and its coordinates moved into the target's frame.
fn read_ooc_source(
    f: &OocFile,
    base: u16,
    origin: [f64; 3],
    xf: Option<&[Moved]>,
    lay: Lay,
    ctx: &Ctx,
    bucket: &mut Bucket,
    stats: &mut [Stats],
    done: &mut i64,
    total: i64,
) -> Result<()> {
    let same_frame = f.header.origin == origin;
    let shift = [f.header.origin[0] - origin[0], f.header.origin[1] - origin[1], f.header.origin[2] - origin[2]];
    let f_idx = f.has_source_index();
    let multi = f.is_multi();
    let own_single = f.own_stride() as usize;
    let mut counters = vec![0u64; stats.len()];
    let w = lay.w;
    for node in 0..f.nodes.len() as u32 {
        ctx.check_cancel()?;
        let pts = f.read_points(node)?;
        if pts.is_empty() {
            continue;
        }
        let block = f.read_attr_block(node)?;
        let lays = f.record_layout(node, &block)?;
        let n = pts.len();
        let out = &mut bucket.mem;
        let at = out.attr.len();
        out.attr.try_reserve(n * w).map_err(|_| "Out of memory while reading".to_string())?;
        out.xyz.try_reserve(n).map_err(|_| "Out of memory while reading".to_string())?;
        out.attr.resize(at + n * w, 0);
        for (i, mut p) in pts.into_iter().enumerate() {
            let (sid, off, len) = lays[i];
            let new_sid = base + sid;
            let rec = &mut out.attr[at + i * w..at + (i + 1) * w];
            rec[0..2].copy_from_slice(&new_sid.to_le_bytes());
            let own = if multi { f.sources[sid as usize].own_stride as usize } else { own_single };
            let own_at = if multi { off + MULTI_RECORD_HEADER as usize } else { off };
            if own != 0 {
                rec[8..8 + own].copy_from_slice(&block[own_at..own_at + own]);
            }
            if lay.has_index {
                let ix = if f_idx {
                    let mut b = [0u8; 8];
                    b.copy_from_slice(&block[off + len - 8..off + len]);
                    b
                } else {
                    counters[sid as usize].to_le_bytes()
                };
                rec[lay.l..lay.l + 8].copy_from_slice(&ix);
            }
            rec[w - 8..].copy_from_slice(&NO_PROV.to_le_bytes());
            counters[sid as usize] += 1;
            if let Some(ms) = xf {
                ms[sid as usize].place(&mut p, f.header.origin, origin, &mut rec[8..8 + own])?;
            } else if !same_frame {
                p.x = (p.x as f64 + shift[0]) as f32;
                p.y = (p.y as f64 + shift[1]) as f32;
                p.z = (p.z as f64 + shift[2]) as f32;
            }
            p.pad = new_sid as u8;
            stats[sid as usize].add(&p);
            out.xyz.push(p);
        }
        *done += n as i64;
        bucket.spill_if_full()?;
        ctx.progress((*done).min(total), total)?;
    }
    Ok(())
}

/// A node of the target as work records (see Lay), each point tagged with
/// where it was.
fn load_target_node(tgt: &OocFile, orig: u32, lay: Lay) -> Result<PointSet> {
    let mut xyz = tgt.read_points(orig)?;
    let n = xyz.len();
    let block = tgt.read_attr_block(orig)?;
    let lays = tgt.record_layout(orig, &block)?;
    let multi = tgt.is_multi();
    let own = tgt.own_stride() as usize;
    let t_idx = tgt.has_source_index();
    let w = lay.w;
    let mut attr = vec![0u8; n * w];
    for i in 0..n {
        let r = &mut attr[i * w..(i + 1) * w];
        let (sid, off, len) = lays[i];
        if multi {
            let body = len - if t_idx { 8 } else { 0 };
            r[..body].copy_from_slice(&block[off..off + body]);
            if t_idx && lay.has_index {
                r[lay.l..lay.l + 8].copy_from_slice(&block[off + body..off + len]);
            }
            xyz[i].pad = sid as u8;
        } else {
            if own != 0 {
                r[8..8 + own].copy_from_slice(&block[off..off + own]);
            }
            if t_idx && lay.has_index {
                r[lay.l..lay.l + 8].copy_from_slice(&block[off + own..off + own + 8]);
            }
            xyz[i].pad = 0;
        }
        r[w - 8..].copy_from_slice(&(((orig as u64) << 32) | i as u64).to_le_bytes());
    }
    Ok(PointSet { xyz, attr, stride: w as u32 })
}

// ── The sink: nodes appended to the clone ────────────────────────────────────

struct AppendSink<'a> {
    file: File,
    path: PathBuf,
    cursor: AtomicU64,
    descs: Mutex<Vec<NodeDesc>>,
    attrs: Mutex<Vec<NodeAttrDesc>>,
    rewritten: Mutex<Vec<bool>>,
    strides: Vec<u32>,
    lay: Lay,
    old_mask: Option<&'a PointMask>,
    new_mask: Mutex<BTreeMap<u32, Vec<u8>>>,
}

impl<'a> AppendSink<'a> {
    /// Claims `len` bytes at the end of the file (8-byte aligned) and writes them.
    fn append(&self, bytes: &[u8]) -> Result<u64> {
        let len = compact::align(bytes.len() as u64);
        let off = self.cursor.fetch_add(len, Ordering::Relaxed);
        if !bytes.is_empty() {
            write_at(&self.file, bytes, off).map_err(|e| format!("I/O error writing {}: {e}", self.path.display()))?;
        }
        Ok(off)
    }


    fn mark(&self, idx: u32) {
        let mut r = lock(&self.rewritten);
        if r.len() <= idx as usize {
            r.resize(idx as usize + 1, false);
        }
        r[idx as usize] = true;
    }
}

impl<'a> NodeSink for AppendSink<'a> {
    fn new_node(&self, level: i32, bmin: [f32; 3], bmax: [f32; 3]) -> Result<u32> {
        let mut d = lock(&self.descs);
        let idx = d.len() as u32;
        if idx as u64 >= i32::MAX as u64 {
            return Err("Too many nodes".into());
        }
        d.push(NodeDesc { self_idx: idx as i32, level, bmin, bmax, ..Default::default() });
        lock(&self.attrs).push(NodeAttrDesc::default());
        Ok(idx)
    }

    fn set_node_box(&self, idx: u32, bmin: [f32; 3], bmax: [f32; 3], level: i32) -> Result<()> {
        let mut d = lock(&self.descs);
        let nd = d.get_mut(idx as usize).ok_or("Node index out of range")?;
        nd.bmin = bmin;
        nd.bmax = bmax;
        nd.level = level;
        Ok(())
    }

    fn link_child(&self, parent: u32, octant: usize, child: u32) -> Result<()> {
        let mut d = lock(&self.descs);
        let nd = d.get_mut(parent as usize).ok_or("Node index out of range")?;
        nd.child_idx[octant] = child as i32;
        nd.child_mask |= 1u8 << octant;
        Ok(())
    }

    fn write_node_payload(&self, idx: u32, xyz: &[Point3f], attr: &[u8]) -> Result<()> {
        let n = xyz.len();
        let w = self.lay.w;
        if attr.len() != n * w {
            return Err(format!("Node {idx}: attribute bytes do not match the point count"));
        }
        if n as u64 > u32::MAX as u64 {
            return Err("A node holds more than 2^32 points".into());
        }
        let es = self.lay.enc_stride();
        let mut recs = vec![0u8; n * es];
        let mut prov = vec![0u64; n];
        for i in 0..n {
            recs[i * es..(i + 1) * es].copy_from_slice(&attr[i * w..i * w + es]);
            let mut b = [0u8; 8];
            b.copy_from_slice(&attr[i * w + es..(i + 1) * w]);
            prov[i] = u64::from_le_bytes(b);
        }
        let enc = encode_multi_node(idx, xyz, &recs, es, &self.strides, self.lay.has_index)?;
        drop(recs);
        let mut pb = Vec::new();
        points_to_bytes(&enc.xyz, &mut pb);
        let pt_off = if n > 0 { self.append(&pb)? } else { 0 };
        let a_off = if n > 0 { self.append(&enc.block)? } else { 0 };
        {
            let mut d = lock(&self.descs);
            let nd = d.get_mut(idx as usize).ok_or("Node index out of range")?;
            nd.data_offset = pt_off;
            nd.point_count = n as u32;
        }
        {
            let mut a = lock(&self.attrs);
            let ad = a.get_mut(idx as usize).ok_or("Node index out of range")?;
            *ad = NodeAttrDesc {
                attr_offset: a_off,
                attr_count: n as u32,
                block_bytes8: if n > 0 { (enc.block.len() / 8) as u32 } else { 0 },
            };
        }
        self.mark(idx);

        if let Some(m) = self.old_mask {
            let mut flags = vec![0u8; n];
            let mut any = false;
            for (k, f) in flags.iter_mut().enumerate() {
                let p = prov[enc.order[k] as usize];
                if p == NO_PROV {
                    continue;
                }
                if let Some(of) = m.flags((p >> 32) as u32) {
                    *f = of.get((p & 0xFFFF_FFFF) as usize).copied().unwrap_or(0);
                    any |= *f != 0;
                }
            }
            if any {
                lock(&self.new_mask).insert(idx, flags);
            }
        }
        Ok(())
    }
}

// ── Point-set helpers ────────────────────────────────────────────────────────

/// k points drawn uniformly (order kept), and the others.
fn split_sample(ps: PointSet, k: usize, rng: &mut Mt19937_64) -> (PointSet, PointSet) {
    let n = ps.len();
    if k >= n {
        let s = ps.stride;
        return (ps, PointSet::with_stride(s));
    }
    if k == 0 {
        let s = ps.stride;
        return (PointSet::with_stride(s), ps);
    }
    let mut sel = Vec::new();
    draw_sorted_sample(k as i64, n as i64, rng, &mut sel);
    let mut a = PointSet::with_stride(ps.stride);
    let mut b = PointSet::with_stride(ps.stride);
    a.reserve(k);
    b.reserve(n - k);
    let mut j = 0;
    for i in 0..n {
        if j < sel.len() && sel[j] as usize == i {
            a.append_from(&ps, i);
            j += 1;
        } else {
            b.append_from(&ps, i);
        }
    }
    (a, b)
}

fn center(nd: &NodeDesc) -> [f32; 3] {
    [(nd.bmin[0] + nd.bmax[0]) * 0.5, (nd.bmin[1] + nd.bmax[1]) * 0.5, (nd.bmin[2] + nd.bmax[2]) * 0.5]
}

#[inline]
fn octant_of(c: &[f32; 3], p: &Point3f) -> usize {
    (p.x >= c[0]) as usize | (((p.y >= c[1]) as usize) << 1) | (((p.z >= c[2]) as usize) << 2)
}

fn partition(ps: PointSet, c: &[f32; 3]) -> Vec<PointSet> {
    let mut out: Vec<PointSet> = (0..8).map(|_| PointSet::with_stride(ps.stride)).collect();
    for i in 0..ps.len() {
        out[octant_of(c, &ps.xyz[i])].append_from(&ps, i);
    }
    out
}

fn child_box(nd: &NodeDesc, c: [f32; 3], o: usize) -> ([f32; 3], [f32; 3]) {
    let mut cmin = nd.bmin;
    let mut cmax = nd.bmax;
    for a in 0..3 {
        if (o >> a) & 1 == 1 {
            cmin[a] = c[a];
        } else {
            cmax[a] = c[a];
        }
    }
    (cmin, cmax)
}

/// Bound `a` of a parent box whose split plane, computed as the builder
/// computes it — (a + b) * 0.5 in float32 — falls exactly on `t`, the
/// child's existing face, when such an `a` exists (it does whenever |t| and
/// |b| are of similar size, as for a box around the local origin). Otherwise
/// the nearest value outside [t, b]; routing never depends on it, since split
/// planes are read back from the children's boxes (Inserter::split_of).
fn parent_bound(t: f32, b: f32) -> f32 {
    let guess = (2.0 * t as f64 - b as f64) as f32;
    let step_out = |v: f32| if b > t { v.next_down() } else { v.next_up() };
    let mut a = guess;
    for _ in 0..256 {
        for c in [a, if b > t { a.next_up() } else { a.next_down() }] {
            if c.is_finite() && (c + b) * 0.5 == t && ((b > t) == (c < t)) {
                return c;
            }
        }
        a = step_out(a);
    }
    // No exact value: the guess, pushed outwards so the box still covers [t, b].
    let mut a = guess;
    while (b > t) != (a < t) {
        a = step_out(a);
    }
    a
}

// ── Insertion ────────────────────────────────────────────────────────────────

struct Inserter<'a, 's> {
    tgt: &'a OocFile,
    sink: &'s AppendSink<'a>,
    tb: TreeBuilder<'s>,
    k: usize,
    cap: usize,
    lay: Lay,
    /// Node index → index in the target's own table (NO_ORIG for nodes that
    /// did not exist there).
    orig: Vec<u32>,
    /// Points in each pre-existing node's subtree, kept current as points
    /// are pulled up.
    sub: Vec<u64>,
    /// Changed nodes not written yet: a node is written once its subtree is
    /// done (when they take more than `flush_at` bytes), the rest at the end.
    payload: HashMap<u32, PointSet>,
    payload_bytes: usize,
    flush_at: usize,
    /// Nodes already written: nothing may change them any more.
    flushed: HashSet<u32>,
    salt: u32,
    ctx: &'a Ctx,
    // ── Out of core ──
    /// Temporary files of the new points that do not fit in memory.
    dir: &'a SpillDir,
    /// A set of at most this many bytes of work records is handled in memory.
    fit_bytes: u64,
    /// Write size of the temporary files.
    chunk: usize,
    /// New points placed so far (progress, out-of-core passes only).
    settled: u64,
    total_new: u64,
    /// Sequential passes over temporary data, and the points they read.
    passes: u64,
    streamed: u64,
}

/// The octant (split planes `c`) holding the whole box, if one does.
fn single_octant(b: ([f32; 3], [f32; 3]), c: &[f32; 3]) -> Option<usize> {
    let mut o = 0;
    for a in 0..3 {
        if b.0[a] >= c[a] {
            o |= 1 << a;
        } else if b.1[a] >= c[a] {
            return None;
        }
    }
    Some(o)
}

/// Bytes a work point set takes in memory.
fn ps_bytes(p: &PointSet) -> usize {
    p.len() * (POINT_BYTES as usize + p.stride as usize)
}

/// Work records of points not yet in the file (provenance NO_PROV).
fn count_new(p: &PointSet) -> u64 {
    let w = p.stride as usize;
    p.attr.chunks_exact(w.max(1)).filter(|r| w >= 8 && r[w - 8..] == NO_PROV.to_le_bytes()).count() as u64
}

impl<'a, 's> Inserter<'a, 's> {
    fn desc(&self, i: u32) -> NodeDesc {
        lock(&self.sink.descs)[i as usize]
    }

    /// The node's split planes: the faces its existing children share (the
    /// planes the tree was really built on), the box centre where it has none.
    fn split_of(&self, nd: &NodeDesc) -> [f32; 3] {
        let mut c = center(nd);
        let d = lock(&self.sink.descs);
        for (o, &ch) in nd.child_idx.iter().enumerate() {
            if ch < 0 {
                continue;
            }
            let cd = &d[ch as usize];
            for a in 0..3 {
                c[a] = if (o >> a) & 1 == 1 { cd.bmin[a] } else { cd.bmax[a] };
            }
        }
        c
    }

    fn rng(&self, nd: &NodeDesc, salt: u32) -> Mt19937_64 {
        node_sample_rng(&nd.bmin, &nd.bmax, nd.level, self.salt ^ salt)
    }

    fn take(&mut self, i: u32) -> Result<PointSet> {
        if let Some(p) = self.payload.remove(&i) {
            self.payload_bytes -= ps_bytes(&p);
            return Ok(p);
        }
        if self.flushed.contains(&i) {
            return Err(format!("Internal error: node {i} changed after it was written"));
        }
        match self.orig.get(i as usize).copied().unwrap_or(NO_ORIG) {
            NO_ORIG => Ok(PointSet::with_stride(self.lay.w as u32)),
            o => load_target_node(self.tgt, o, self.lay),
        }
    }

    fn put(&mut self, i: u32, p: PointSet) {
        self.payload_bytes += ps_bytes(&p);
        if let Some(old) = self.payload.insert(i, p) {
            self.payload_bytes -= ps_bytes(&old);
        }
    }

    /// The subtree of `c` is complete — nothing above will touch it again
    /// (pulls from a node's children happen before it recurses into them):
    /// when the changed nodes take too much memory, its changed nodes are
    /// written now. Changed nodes always hang below changed nodes, so the
    /// walk follows them only.
    fn done_with(&mut self, c: u32) -> Result<()> {
        if self.payload_bytes <= self.flush_at {
            return Ok(());
        }
        let mut stack = vec![c];
        while let Some(i) = stack.pop() {
            let Some(p) = self.payload.remove(&i) else { continue };
            self.payload_bytes -= ps_bytes(&p);
            self.sink.write_node_payload(i, &p.xyz, &p.attr)?;
            self.flushed.insert(i);
            drop(p);
            stack.extend(self.desc(i).child_idx.iter().filter(|&&ch| ch >= 0).map(|&ch| ch as u32));
        }
        Ok(())
    }

    fn fits(&self, n: u64) -> bool {
        n.saturating_mul(POINT_BYTES + self.lay.w as u64) <= self.fit_bytes
    }

    fn bucket(&self) -> Bucket<'a> {
        Bucket::new(self.lay.w as u32, self.dir, self.chunk, self.chunk)
    }

    fn settle(&mut self, n: u64) -> Result<()> {
        self.settled += n;
        self.ctx.progress(self.settled.min(self.total_new) as i64, self.total_new as i64)
    }

    /// A leaf's new content: kept as a leaf, or built into a subtree.
    fn store_or_split(&mut self, x: u32, nd: &NodeDesc, pts: PointSet) -> Result<()> {
        if self.tb.is_leaf(pts.len(), nd.level) {
            self.put(x, pts);
            Ok(())
        } else {
            self.tb.build_node(pts, nd.bmin, nd.bmax, nd.level, x)
        }
    }

    /// `d`: old points handed down from above; `m`: new points. Both inside x.
    fn insert(&mut self, x: u32, d: PointSet, m: PointSet) -> Result<()> {
        self.ctx.check_cancel()?;
        let nd = self.desc(x);
        if nd.child_mask == 0 {
            let mut pts = self.take(x)?;
            pts.extend(d);
            pts.extend(m);
            return self.store_or_split(x, &nd, pts);
        }
        let s = self.take(x)?;
        let k = self.k;
        let n_old = self.sub[x as usize] + d.len() as u64;
        let mm = m.len() as u64;
        let total = n_old + mm;
        // Old points in the new sample, in proportion (rounded).
        let mut h = ((k as u128 * n_old as u128 + total as u128 / 2) / total.max(1) as u128) as usize;
        let mut want_new = k - h.min(k);
        if want_new as u64 > mm {
            want_new = mm as usize;
            h = k - want_new;
        }
        let mut pool = s;
        pool.extend(d);
        if pool.len() < h {
            self.pull(&nd, h - pool.len(), &mut pool)?;
        }
        let h = h.min(pool.len());
        let (keep_old, down_old) = split_sample(pool, h, &mut self.rng(&nd, 0x0A11));
        let (keep_new, down_new) = split_sample(m, want_new, &mut self.rng(&nd, 0x0A12));
        let mut mine = keep_old;
        mine.extend(keep_new);
        self.put(x, mine);

        let c = self.split_of(&nd);
        let dp = partition(down_old, &c);
        let mp = partition(down_new, &c);
        for (o, (dd, mo)) in dp.into_iter().zip(mp).enumerate() {
            let ch = self.desc(x).child_idx[o];
            if dd.is_empty() && mo.is_empty() {
            } else if ch < 0 {
                let mut all = dd;
                all.extend(mo);
                let (cmin, cmax) = child_box(&nd, c, o);
                let cidx = self.sink.new_node(nd.level + 1, cmin, cmax)?;
                self.sink.link_child(x, o, cidx)?;
                self.tb.build_node(all, cmin, cmax, nd.level + 1, cidx)?;
            } else if !mo.is_empty() {
                self.insert(ch as u32, dd, mo)?;
            } else {
                self.absorb(ch as u32, dd)?;
            }
            if ch >= 0 {
                self.done_with(ch as u32)?;
            }
        }
        Ok(())
    }

    /// insert() for new points that may not fit in memory: the same
    /// decisions, with the new points streamed from disk — the node's share
    /// drawn by index in one pass, the rest routed to per-octant temporary
    /// files. Subsets that fit go back to the in-memory path.
    fn insert_big(&mut self, x: u32, d: PointSet, m: Big) -> Result<()> {
        self.ctx.check_cancel()?;
        if self.fits(m.len() + d.len() as u64) {
            let mm = m.len();
            let m = m.load()?;
            self.insert(x, d, m)?;
            return self.settle(mm);
        }
        let nd = self.desc(x);
        if nd.child_mask == 0 {
            let mut pts = self.take(x)?;
            pts.extend(d);
            return self.build_big(x, nd.bmin, nd.bmax, nd.level, m.prepend(pts));
        }
        let s = self.take(x)?;
        let k = self.k;
        let n_old = self.sub[x as usize] + d.len() as u64;
        let mm = m.len();
        let total = n_old + mm;
        let mut h = ((k as u128 * n_old as u128 + total as u128 / 2) / total.max(1) as u128) as usize;
        let mut want_new = k - h.min(k);
        if want_new as u64 > mm {
            want_new = mm as usize;
            h = k - want_new;
        }
        let mut pool = s;
        pool.extend(d);
        if pool.len() < h {
            self.pull(&nd, h - pool.len(), &mut pool)?;
        }
        let h = h.min(pool.len());
        let (keep_old, down_old) = split_sample(pool, h, &mut self.rng(&nd, 0x0A11));

        let mut sel = Vec::new();
        draw_sorted_sample(want_new as i64, mm as i64, &mut self.rng(&nd, 0x0A12), &mut sel);
        let c = self.split_of(&nd);
        let w = self.lay.w as u32;
        let mut parts: Vec<Big> = Vec::with_capacity(8);
        let keep_new = if let Some(o) = single_octant(m.bbox(), &c) {
            // All of it goes to one child: the node's share is read by index
            // and the rest goes down as it is, without a pass over the file.
            let mut m = m;
            let kn = m.take(&sel)?;
            let mut m = Some(m);
            for q in 0..8 {
                parts.push(if q == o { m.take().ok_or("internal")? } else { Big::from_mem(PointSet::with_stride(w)) });
            }
            kn
        } else {
            self.passes += 1;
            self.streamed += m.len();
            let mut kn = PointSet::with_stride(w);
            let mut buckets: Vec<Bucket> = (0..8).map(|_| self.bucket()).collect();
            let mut si = 0usize;
            m.drain(self.ctx, |g, p, a| {
                if si < sel.len() && sel[si] as u64 == g {
                    si += 1;
                    kn.push(*p, a);
                    Ok(())
                } else {
                    buckets[octant_of(&c, p)].push(p, a)
                }
            })?;
            for b in buckets {
                parts.push(b.finish()?);
            }
            kn
        };
        let placed = keep_new.len() as u64;
        let mut mine = keep_old;
        mine.extend(keep_new);
        self.put(x, mine);
        self.settle(placed)?;

        let dp = partition(down_old, &c);
        for (o, (dd, mo)) in dp.into_iter().zip(parts).enumerate() {
            let ch = self.desc(x).child_idx[o];
            if dd.is_empty() && mo.is_empty() {
            } else if ch < 0 {
                let (cmin, cmax) = child_box(&nd, c, o);
                let cidx = self.sink.new_node(nd.level + 1, cmin, cmax)?;
                self.sink.link_child(x, o, cidx)?;
                self.build_big(cidx, cmin, cmax, nd.level + 1, mo.prepend(dd))?;
            } else if !mo.is_empty() {
                self.insert_big(ch as u32, dd, mo)?;
            } else {
                self.absorb(ch as u32, dd)?;
            }
            if ch >= 0 {
                self.done_with(ch as u32)?;
            }
        }
        Ok(())
    }

    /// A fresh subtree (or an overflowing leaf rebuilt as one) over points
    /// that may not fit in memory: what TreeBuilder::build_node does — a
    /// uniform sample of internal_max points, the rest split at the box
    /// centre — one level per sequential pass until a piece fits.
    fn build_big(&mut self, idx: u32, bmin: [f32; 3], bmax: [f32; 3], level: i32, mut big: Big) -> Result<()> {
        self.ctx.check_cancel()?;
        let n = big.len();
        if self.fits(n) || self.tb.is_leaf(n as usize, level) {
            let ps = big.load()?;
            let fresh = count_new(&ps);
            self.tb.build_node(ps, bmin, bmax, level, idx)?;
            return self.settle(fresh);
        }
        self.sink.set_node_box(idx, bmin, bmax, level)?;
        let k = (self.tb.params.internal_max as u64).min(n);
        let mut sel = Vec::new();
        draw_sorted_sample(k as i64, n as i64, &mut node_sample_rng(&bmin, &bmax, level, 0), &mut sel);
        let c = [(bmin[0] + bmax[0]) * 0.5, (bmin[1] + bmax[1]) * 0.5, (bmin[2] + bmax[2]) * 0.5];
        let child_box = |o: usize| {
            let mut cmin = bmin;
            let mut cmax = bmax;
            for a in 0..3 {
                if (o >> a) & 1 == 1 {
                    cmin[a] = c[a];
                } else {
                    cmax[a] = c[a];
                }
            }
            (cmin, cmax)
        };
        if let Some(o) = single_octant(big.bbox(), &c) {
            // One child gets everything: the sample is read by index and the
            // rest goes down without a pass over the file (a box much larger
            // than the data — the top of a grown tree — costs nothing).
            let sample = big.take(&sel)?;
            self.sink.write_node_payload(idx, &sample.xyz, &sample.attr)?;
            self.flushed.insert(idx);
            self.settle(count_new(&sample))?;
            drop(sample);
            if big.is_empty() {
                return Ok(());
            }
            let (cmin, cmax) = child_box(o);
            let cidx = self.sink.new_node(level + 1, cmin, cmax)?;
            self.sink.link_child(idx, o, cidx)?;
            return self.build_big(cidx, cmin, cmax, level + 1, big);
        }
        self.passes += 1;
        self.streamed += big.len();
        let mut sample = PointSet::with_stride(self.lay.w as u32);
        let mut buckets: Vec<Bucket> = (0..8).map(|_| self.bucket()).collect();
        let mut si = 0usize;
        big.drain(self.ctx, |g, p, a| {
            if si < sel.len() && sel[si] as u64 == g {
                si += 1;
                sample.push(*p, a);
                Ok(())
            } else {
                buckets[octant_of(&c, p)].push(p, a)
            }
        })?;
        self.sink.write_node_payload(idx, &sample.xyz, &sample.attr)?;
        self.flushed.insert(idx);
        let fresh = count_new(&sample);
        drop(sample);
        self.settle(fresh)?;
        for (o, b) in buckets.into_iter().enumerate() {
            let part = b.finish()?;
            if part.is_empty() {
                continue;
            }
            let (cmin, cmax) = child_box(o);
            let cidx = self.sink.new_node(level + 1, cmin, cmax)?;
            self.sink.link_child(idx, o, cidx)?;
            self.build_big(cidx, cmin, cmax, level + 1, part)?;
        }
        Ok(())
    }

    /// Old points handed down into a subtree that receives nothing new.
    fn absorb(&mut self, c: u32, d: PointSet) -> Result<()> {
        let nd = self.desc(c);
        if nd.child_mask == 0 {
            let mut pts = self.take(c)?;
            pts.extend(d);
            return self.store_or_split(c, &nd, pts);
        }
        let mut s = self.take(c)?;
        if s.len() + d.len() <= self.cap {
            self.sub[c as usize] += d.len() as u64;
            s.extend(d);
            self.put(c, s);
            Ok(())
        } else {
            self.put(c, s);
            self.insert(c, d, PointSet::with_stride(self.lay.w as u32))
        }
    }

    /// Moves `need` points up from x's children into `pool`, from each child
    /// in proportion to its subtree (a stratified uniform sample of x's
    /// subtree below x).
    fn pull(&mut self, nd: &NodeDesc, need: usize, pool: &mut PointSet) -> Result<()> {
        let kids: Vec<(u32, u64)> = nd
            .child_idx
            .iter()
            .filter(|&&c| c >= 0)
            .map(|&c| (c as u32, self.sub[c as usize]))
            .filter(|&(_, n)| n > 0)
            .collect();
        let sum: u64 = kids.iter().map(|k| k.1).sum();
        if sum == 0 || need == 0 {
            return Ok(());
        }
        let need = (need as u64).min(sum);
        // Largest-remainder apportionment, deterministic.
        let mut quota: Vec<u64> = kids.iter().map(|&(_, n)| need * n / sum).collect();
        let mut left = need - quota.iter().sum::<u64>();
        let mut order: Vec<usize> = (0..kids.len()).collect();
        order.sort_by_key(|&i| std::cmp::Reverse(((need * kids[i].1) % sum, kids[i].0)));
        for &i in &order {
            if left == 0 {
                break;
            }
            quota[i] += 1;
            left -= 1;
        }
        for (i, &(c, _)) in kids.iter().enumerate() {
            let q = quota[i] as usize;
            if q == 0 {
                continue;
            }
            let cd = self.desc(c);
            let mut sc = self.take(c)?;
            if sc.len() < q && cd.child_mask != 0 {
                self.pull(&cd, q - sc.len(), &mut sc)?;
            }
            let q = q.min(sc.len());
            let (got, rest) = split_sample(sc, q, &mut self.rng(&cd, 0x0A13));
            pool.extend(got);
            self.sub[c as usize] -= q as u64;
            self.put(c, rest);
        }
        Ok(())
    }
}

/// Points in each node's subtree (post-order).
fn subtree_counts(descs: &[NodeDesc]) -> Vec<u64> {
    fn rec(d: &[NodeDesc], i: usize, out: &mut [u64]) -> u64 {
        let mut s = d[i].point_count as u64;
        for &c in &d[i].child_idx {
            if c >= 0 {
                s += rec(d, c as usize, out);
            }
        }
        out[i] = s;
        s
    }
    let mut out = vec![0u64; descs.len()];
    rec(descs, 0, &mut out);
    out
}

fn contains(nd_min: [f32; 3], nd_max: [f32; 3], bmin: [f32; 3], bmax: [f32; 3]) -> bool {
    (0..3).all(|k| bmin[k] >= nd_min[k] && bmax[k] <= nd_max[k])
}

// ── Driver ───────────────────────────────────────────────────────────────────

pub fn run_append(req: &AppendRequest, ctx: &Ctx) -> Result<AppendSummary> {
    if req.srcs.is_empty() {
        return Err("No files to add".into());
    }
    let canon = |p: &Path| std::fs::canonicalize(p).unwrap_or_else(|_| p.to_path_buf());
    let target_c = canon(&req.target);
    let out_path = req.output.clone().unwrap_or_else(|| req.target.clone());
    {
        let mut seen: Vec<PathBuf> = Vec::new();
        for p in &req.srcs {
            let c = canon(p);
            if c == target_c {
                return Err(format!("{} is the cloud the data is added to", p.display()));
            }
            if req.output.is_some() && c == canon(&out_path) {
                return Err(format!("The output would overwrite the source {}", p.display()));
            }
            if seen.contains(&c) {
                return Err(format!("{} is listed twice", p.display()));
            }
            seen.push(c);
        }
    }
    let pool = rayon::ThreadPoolBuilder::new()
        .num_threads(ctx.threads.max(1))
        .thread_name(|i| format!("ooc-append-{i}"))
        .build()
        .map_err(|e| format!("Cannot start the worker pool: {e}"))?;
    pool.install(|| append_in_pool(req, &out_path, ctx))
}

enum NewSrc {
    LasE57 { path: PathBuf, info: SourceInfo },
    Ooc { file: OocFile },
}

fn append_in_pool(req: &AppendRequest, out_path: &Path, ctx: &Ctx) -> Result<AppendSummary> {
    // ── The target ───────────────────────────────────────────────────────────
    ctx.phase("open target");
    let tgt = OocFile::open(&req.target)?;
    let mut params = BuildParams {
        internal_max: tgt.header.internal_max,
        leaf_max: tgt.header.leaf_max,
        max_level: tgt.header.max_level,
    };
    validate_build_params(&params).map_err(|e| format!("{}: unusable build parameters: {e}", req.target.display()))?;
    let origin = tgt.header.origin;
    let has_index = tgt.has_source_index();
    let rigid = match &req.transform {
        Some(m) => Some(Rigid::from_matrix(m)?).filter(|r| !r.is_identity()),
        None => None,
    };
    let old_points = tgt.header.total_points;

    let old_mask = PointMask::load(
        &sidecar_path(&req.target, ".ooc1mask"),
        &tgt.nodes.iter().map(|n| n.point_count).collect::<Vec<_>>(),
    )
    .unwrap_or_else(|e| {
        ctx.warn(&format!("{e}; hidden points and labels are not carried over"));
        None
    });

    // ── Sources: the target's own, then the new files ────────────────────────
    ctx.phase("probe sources");
    let mut entries = sources_of_file(&tgt)?;
    let n_existing = entries.len();
    let mut news: Vec<NewSrc> = Vec::new();
    let mut new_ids: Vec<(usize, usize)> = Vec::new(); // per NewSrc: (first id, count)
    let mut estimate: i64 = 0;
    for p in &req.srcs {
        ctx.check_cancel()?;
        let first = entries.len();
        let is_ooc = p.extension().map(|e| e.to_string_lossy().eq_ignore_ascii_case("ooc")).unwrap_or(false);
        if is_ooc {
            let f = OocFile::open(p)?;
            let mut es = sources_of_file(&f)?;
            estimate += f.header.total_points as i64;
            new_ids.push((first, es.len()));
            entries.append(&mut es);
            news.push(NewSrc::Ooc { file: f });
        } else {
            if kind_of(p).is_none() {
                return Err(format!("{}: only .las, .e57 and .ooc files can be added", p.display()));
            }
            let info = probe(p, has_index, ctx)?;
            let est = peek_bbox(p).estimated_points.max(0);
            estimate += est;
            let name = p.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
            let mut blobs = info.blobs.clone();
            if !info.crs_wkt.is_empty() {
                blobs.push(OocBlob { tag: tag::Wkt, flags: 0, data: info.crs_wkt.as_bytes().to_vec() });
            }
            for b in &blobs {
                if b.flags > 0xFFFF {
                    return Err(format!("{}: blob sub-index {} too large to merge", p.display(), b.flags));
                }
            }
            entries.push(SrcEntry {
                name,
                schema: info.schema,
                own: if info.schema == AttrSchema::None { 0 } else { info.attr_stride },
                real_index: has_index && info.schema != AttrSchema::None,
                json: Value::Null,
                atsc: attr_schema_json(&info),
                blobs,
            });
            new_ids.push((first, 1));
            news.push(NewSrc::LasE57 { path: p.clone(), info });
        }
    }
    if entries.len() > MAX_SOURCES {
        return Err(format!(
            "Too many sources: {} (a file holds at most {MAX_SOURCES})",
            entries.len()
        ));
    }

    // CRS: added data is taken as given; say so when it declares another one.
    // Aligned data takes the cloud's (see below), so there is nothing to say.
    let tgt_wkts: Vec<&[u8]> = entries[..n_existing].iter().filter_map(|e| e.wkt()).filter(|w| !w.is_empty()).collect();
    let tgt_wkt: Option<Vec<u8>> =
        tgt.find_blob(tag::Wkt, 0).filter(|w| !w.is_empty()).or_else(|| tgt_wkts.first().map(|w| w.to_vec()));
    for e in entries[n_existing..].iter().filter(|_| rigid.is_none()) {
        if let (Some(w), Some(t)) = (e.wkt().filter(|w| !w.is_empty()), tgt_wkts.first()) {
            if w != *t {
                ctx.warn(&format!(
                    "{} declares a different coordinate system than the cloud; its points are added as given, without reprojection",
                    e.name
                ));
            }
        }
    }

    let old_record_bytes = if tgt.is_multi() { tgt.header.attr_stride - MULTI_RECORD_HEADER - if has_index { 8 } else { 0 } } else { 0 };
    let record_bytes = entries.iter().map(|e| (e.own + 7) & !7).max().unwrap_or(0).max(old_record_bytes);
    let lay = Lay::new(record_bytes, has_index);
    let strides: Vec<u32> = entries.iter().map(|e| multi_source_stride(e.own, has_index)).collect();

    // ── Memory: what is handled in memory, what goes through disk ───────────
    // The new points are kept in memory when they fit; otherwise they are
    // written to temporary files next to the output and distributed down the
    // tree one level per sequential pass, each piece back in memory as soon
    // as it fits. Changed nodes are written as soon as their subtree is done
    // once they take more than a share of the budget.
    let budget: u64 = if ctx.available_memory > 0 {
        (ctx.available_memory as f64 * 0.5) as u64
    } else {
        4 << 30
    };
    // In-memory insertion holds about three copies of a set (the set, the
    // drawn sample and the partition), the tree builder two.
    let fit_bytes = (budget / 3).max(64 << 20);
    let chunk = ((budget / 256) as usize).clamp(4 << 20, 64 << 20);
    let flush_at = (budget / 4) as usize;
    let spill_dir = SpillDir::new(
        out_path.parent().filter(|p| !p.as_os_str().is_empty()).unwrap_or(Path::new(".")).join(format!(
            ".{}.append-{}.spill",
            out_path.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default(),
            std::process::id()
        )),
    );

    // ── Aligned data: how each new source moves ──────────────────────────────
    let moved: Vec<Option<Moved>> = entries
        .iter()
        .enumerate()
        .map(|(id, e)| match rigid {
            Some(t) if id >= n_existing => Moved::new(t, e.schema, &e.blobs, &e.name).map(Some),
            _ => Ok(None),
        })
        .collect::<Result<_>>()?;
    let moved_slice: Vec<Moved> = moved
        .iter()
        .map(|m| m.as_ref().map(|m| Moved { t: m.t, las: m.las }).unwrap_or(Moved { t: Rigid::IDENTITY, las: None }))
        .collect();

    // ── Read the new points in the target's frame ────────────────────────────
    let mut newp = Bucket::new(lay.w as u32, &spill_dir, fit_bytes as usize, chunk);
    let mut stats = vec![Stats::default(); entries.len()];
    let mut done: i64 = 0;
    ctx.phase("read new data");
    for (k, ns) in news.iter().enumerate() {
        let (first, count) = new_ids[k];
        if news.len() > 1 {
            ctx.phase(&format!("read source {}", k + 1));
        }
        match ns {
            NewSrc::LasE57 { path, info } => {
                read_las_e57(path, info, first as u16, origin, moved[first].as_ref(), lay, ctx, &mut newp, &mut stats[first], &mut done, estimate)?;
                if stats[first].count == 0 {
                    return Err(format!("{} contains no points", path.display()));
                }
            }
            NewSrc::Ooc { file } => {
                let xf = rigid.map(|_| &moved_slice[first..first + count]);
                read_ooc_source(file, first as u16, origin, xf, lay, ctx, &mut newp, &mut stats[first..first + count], &mut done, estimate)?;
            }
        }
    }
    if newp.is_empty() {
        return Err("The files to add contain no points".into());
    }
    let newp = newp.finish()?;
    let added = newp.len();
    if newp.on_disk() > 0 {
        ctx.info(&format!(
            "append: {} new points (~{} MB) do not fit the memory budget ({} MB); they are inserted out of core",
            added,
            (added * (POINT_BYTES + lay.w as u64)) >> 20,
            budget >> 20
        ));
    }

    // New sources' SRCL entries, now that their counts and boxes are known.
    for (k, ns) in news.iter().enumerate() {
        let (first, count) = new_ids[k];
        for id in first..first + count {
            let st = stats[id];
            let e = &mut entries[id];
            match ns {
                NewSrc::LasE57 { path, info, .. } => {
                    let md = std::fs::metadata(path).ok();
                    e.json = json!({
                        "file": e.name,
                        "path": std::fs::canonicalize(path).unwrap_or_else(|_| path.clone()).to_string_lossy(),
                        "sourceBytes": md.map(|m| m.len()).unwrap_or(0),
                        "format": format_name(info.format),
                        "formatId": info.format as u32,
                        "schema": schema_name(info.schema),
                        "schemaId": info.schema as u32,
                        "attrStride": e.own,
                        "canonFieldMask": info.canon_field_mask,
                        "lasRecordLen": info.las_record_len,
                        "lasPointFormat": info.las_point_format,
                        "hasCrs": !info.crs_wkt.is_empty(),
                        "ownOrigin": info.origin.to_vec(),
                        "pointCount": st.count,
                        "bboxMin": world3(st.lmin, origin),
                        "bboxMax": world3(st.lmax, origin),
                    });
                }
                NewSrc::Ooc { file } => {
                    // Its world boxes and own origins stay valid; the count
                    // is what was actually read.
                    e.json["pointCount"] = json!(st.count);
                    if !file.has_source_index() {
                        e.real_index = false;
                    }
                }
            }
        }
    }

    // ── Aligned sources: archive, CRS and provenance follow the move ─────────
    if let Some(t) = rigid {
        let wkt_str = tgt_wkt.as_ref().map(|w| String::from_utf8_lossy(w).into_owned()).unwrap_or_default();
        for id in n_existing..entries.len() {
            let st = stats[id];
            let bmin = [st.lmin[0] as f64 + origin[0], st.lmin[1] as f64 + origin[1], st.lmin[2] as f64 + origin[2]];
            let bmax = [st.lmax[0] as f64 + origin[0], st.lmax[1] as f64 + origin[1], st.lmax[2] as f64 + origin[2]];
            let e = &mut entries[id];
            // The data's own coordinate system before the move, so an export
            // "in the original coordinates" can declare it again.
            let own_wkt = e.wkt().map(|w| String::from_utf8_lossy(w).into_owned()).unwrap_or_default();
            let mut blobs = Vec::with_capacity(e.blobs.len() + 1);
            for b in std::mem::take(&mut e.blobs) {
                let data = match (b.tag, b.flags) {
                    (x, 0) if x == tag::Wkt => continue,
                    (x, 0) if x == tag::LasHeader => match &moved[id].as_ref().and_then(|m| m.las) {
                        Some(q) => q.patch_header(&b.data, bmin, bmax, tgt_wkt.is_some()),
                        None => b.data,
                    },
                    (x, 0) if x == tag::LasVlrs => replace_las_crs(&b.data, false, tgt_wkt.as_deref()),
                    (x, 0) if x == tag::LasEvlrs => replace_las_crs(&b.data, true, None),
                    (x, 0) if x == tag::E57Scans => move_e57_scans(&b.data, &t, &wkt_str).map_err(|m| format!("{}: {m}", e.name))?,
                    (x, 0) if x == tag::E57Images => move_e57_images(&b.data, &t).map_err(|m| format!("{}: {m}", e.name))?,
                    _ => b.data,
                };
                blobs.push(OocBlob { tag: b.tag, flags: b.flags, data });
            }
            // A LAS that declared no CRS in its VLRs still gets the cloud's.
            if e.schema == AttrSchema::RawLas && tgt_wkt.is_some() && !blobs.iter().any(|b| b.tag == tag::LasVlrs && b.flags == 0) {
                blobs.push(OocBlob { tag: tag::LasVlrs, flags: 0, data: replace_las_crs(&[], false, tgt_wkt.as_deref()) });
            }
            if let Some(w) = &tgt_wkt {
                blobs.push(OocBlob { tag: tag::Wkt, flags: 0, data: w.clone() });
            }
            e.blobs = blobs;
            // Earlier alignments of the same data compose with this one.
            let prev = e
                .json
                .get("registration")
                .and_then(|r| r.get("matrix"))
                .and_then(|m| m.as_array())
                .and_then(|a| {
                    let v: Vec<f64> = a.iter().filter_map(|x| x.as_f64()).collect();
                    (v.len() == 16).then(|| {
                        let mut m = [0.0; 16];
                        m.copy_from_slice(&v);
                        m
                    })
                })
                .and_then(|m| Rigid::from_matrix(&m).ok())
                .unwrap_or(Rigid::IDENTITY);
            let total = t.compose(&prev);
            // A data set aligned twice keeps the system it had the first time.
            let original_wkt = e
                .json
                .get("registration")
                .and_then(|r| r.get("originalWkt"))
                .and_then(|w| w.as_str())
                .map(str::to_string)
                .unwrap_or(own_wkt);
            e.json["registration"] = json!({
                "matrix": total.to_matrix().to_vec(),
                "rigid": true,
                "at": now_iso_utc(),
                "originalWkt": original_wkt,
            });
            e.json["hasCrs"] = json!(tgt_wkt.is_some());
            e.json["bboxMin"] = json!(bmin.to_vec());
            e.json["bboxMax"] = json!(bmax.to_vec());
            if let Some(o) = e.json.get("ownOrigin").and_then(|o| o.as_array()).and_then(|a| {
                let v: Vec<f64> = a.iter().filter_map(|x| x.as_f64()).collect();
                (v.len() == 3).then(|| [v[0], v[1], v[2]])
            }) {
                e.json["ownOrigin"] = json!(t.apply(o).to_vec());
            }
        }
    }

    // ── Grow the root until it holds the new points ──────────────────────────
    let mut nbmin = [f32::INFINITY; 3];
    let mut nbmax = [f32::NEG_INFINITY; 3];
    for st in &stats[n_existing..] {
        for k in 0..3 {
            nbmin[k] = nbmin[k].min(st.lmin[k]);
            nbmax[k] = nbmax[k].max(st.lmax[k]);
        }
    }
    if !nbmin.iter().chain(nbmax.iter()).all(|v| v.is_finite()) {
        return Err("The files to add contain no points with finite coordinates".into());
    }
    let mut chain: Vec<(NodeDesc, usize)> = Vec::new(); // (box-only desc, octant of the node below)
    {
        let (mut bmin, mut bmax) = (tgt.nodes[0].bmin, tgt.nodes[0].bmax);
        while !contains(bmin, bmax, nbmin, nbmax) {
            let mut pmin = bmin;
            let mut pmax = bmax;
            let mut oct = 0usize;
            for a in 0..3 {
                // Grow towards the new data; along an axis that needs no
                // room, towards the side its centre lies on.
                let down = if nbmin[a] < bmin[a] {
                    true
                } else if nbmax[a] > bmax[a] {
                    false
                } else {
                    (nbmin[a] + nbmax[a]) < (bmin[a] + bmax[a])
                };
                if down {
                    pmin[a] = parent_bound(bmin[a], bmax[a]);
                    oct |= 1 << a;
                } else {
                    pmax[a] = parent_bound(bmax[a], bmin[a]);
                }
            }
            chain.push((NodeDesc { bmin: pmin, bmax: pmax, ..Default::default() }, oct));
            bmin = pmin;
            bmax = pmax;
            if chain.len() > 24 {
                return Err("The data to add lies too far from the cloud to share its octree".into());
            }
        }
    }
    let e = chain.len() as u32;
    if e > 0 {
        params.max_level += e;
        if params.max_level > 24 {
            return Err("The data to add lies too far from the cloud: the octree would exceed 24 levels".into());
        }
        ctx.info(&format!("append: the new data extends past the cloud; the tree grows by {e} level(s) at the top"));
    }

    // Float precision of the render coordinates over the new extent.
    {
        let mut ext = [0f64; 3];
        for k in 0..3 {
            let lo = tgt.header.global_bmin[k].min(nbmin[k]) as f64;
            let hi = tgt.header.global_bmax[k].max(nbmax[k]) as f64;
            ext[k] = (hi - lo).max(lo.abs().max(hi.abs()) * 2.0);
        }
        let res = float_resolution(ext);
        if res > 0.001 {
            ctx.warn(&format!(
                "After adding, the cloud spans so far from its origin that the render coordinates resolve only {:.1} mm \
                 (stored attributes keep full precision). Are the files in the same coordinate system?",
                res * 1000.0
            ));
        }
    }

    // ── Node table of the result ─────────────────────────────────────────────
    let n0 = tgt.nodes.len();
    let mut descs = tgt.nodes.clone();
    let mut attrs: Vec<NodeAttrDesc> =
        if tgt.attr_nodes.is_empty() { vec![NodeAttrDesc::default(); n0] } else { tgt.attr_nodes.clone() };
    let mut orig: Vec<u32> = (0..n0 as u32).collect();
    let moved_root = if e > 0 {
        let r = n0 as u32;
        let mut rd = descs[0];
        rd.self_idx = r as i32;
        descs.push(rd);
        attrs.push(attrs[0]);
        orig.push(0);
        orig[0] = NO_ORIG;
        for nd in descs.iter_mut() {
            nd.level += e as i32;
        }
        // chain[e-1] is the top; chain[0] the parent of the old root.
        let mut below = r as i32;
        let mut idxs = vec![0u32; e as usize];
        for j in 0..e as usize {
            idxs[j] = if j + 1 == e as usize { 0 } else { (descs.len() + j) as u32 };
        }
        let mut extra: Vec<NodeDesc> = Vec::new();
        for j in 0..e as usize {
            let (bx, oct) = chain[j];
            let mut nd = NodeDesc {
                bmin: bx.bmin,
                bmax: bx.bmax,
                level: (e as usize - 1 - j) as i32,
                self_idx: idxs[j] as i32,
                ..Default::default()
            };
            nd.child_idx[oct] = below;
            nd.child_mask = 1 << oct;
            below = idxs[j] as i32;
            if idxs[j] == 0 {
                descs[0] = nd;
            } else {
                extra.push(nd);
            }
        }
        for nd in extra {
            descs.push(nd);
            attrs.push(NodeAttrDesc::default());
            orig.push(NO_ORIG);
        }
        Some(r)
    } else {
        None
    };
    let initial_nodes = descs.len();
    let sub = subtree_counts(&descs);
    if sub[0] != old_points {
        return Err(format!("{}: the node table holds {} points, the header says {old_points}", req.target.display(), sub[0]));
    }

    // ── Clone the target and open the clone ──────────────────────────────────
    ctx.phase("clone target");
    let dir = out_path.parent().filter(|p| !p.as_os_str().is_empty()).unwrap_or(Path::new("."));
    let tmp = dir.join(format!(
        ".{}.append-{}.tmp",
        out_path.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default(),
        std::process::id()
    ));
    let _ = std::fs::remove_file(&tmp);
    // std::fs::copy clones the file where the filesystem can (clonefile on
    // macOS, copy_file_range/reflink on Linux): no data is copied there.
    std::fs::copy(&req.target, &tmp).map_err(|e| format!("Cannot copy {} for the update: {e}", req.target.display()))?;
    struct TmpGuard(PathBuf, bool);
    impl Drop for TmpGuard {
        fn drop(&mut self) {
            if !self.1 {
                let _ = std::fs::remove_file(&self.0);
            }
        }
    }
    let mut guard = TmpGuard(tmp.clone(), false);
    let file = OpenOptions::new().read(true).write(true).open(&tmp).map_err(|e| format!("Cannot open {}: {e}", tmp.display()))?;
    let start = compact::align(tgt.len);

    let sink = AppendSink {
        file,
        path: tmp.clone(),
        cursor: AtomicU64::new(start),
        descs: Mutex::new(descs),
        attrs: Mutex::new(attrs),
        rewritten: Mutex::new(vec![false; initial_nodes]),
        strides: strides.clone(),
        lay,
        old_mask: old_mask.as_ref(),
        new_mask: Mutex::new(BTreeMap::new()),
    };

    // ── Insert ───────────────────────────────────────────────────────────────
    ctx.phase("insert into the tree");
    let total_after = old_points + added;
    let mut ins = Inserter {
        tgt: &tgt,
        sink: &sink,
        tb: TreeBuilder { w: &sink, params, stride: lay.w, progress: None },
        k: params.internal_max as usize,
        cap: params.internal_max as usize + params.internal_max as usize / 2,
        lay,
        orig,
        sub,
        payload: HashMap::new(),
        payload_bytes: 0,
        flush_at,
        flushed: HashSet::new(),
        salt: 0xA9E0_0000 ^ (total_after as u32) ^ ((total_after >> 32) as u32),
        ctx,
        dir: &spill_dir,
        fit_bytes,
        chunk,
        settled: 0,
        total_new: added,
        passes: 0,
        streamed: 0,
    };
    if let Some(r) = moved_root {
        // The old root changes index: its points go through the sink so its
        // mask entries follow it.
        let p = ins.take(r)?;
        ins.put(r, p);
    }
    if newp.on_disk() == 0 {
        ins.insert(0, PointSet::with_stride(lay.w as u32), newp.load()?)?;
    } else {
        ins.insert_big(0, PointSet::with_stride(lay.w as u32), newp)?;
    }
    if ins.passes > 0 {
        ctx.info(&format!(
            "append: out of core, {} pass(es) over temporary data ({:.1} × the new points), {} nodes written early",
            ins.passes,
            ins.streamed as f64 / added.max(1) as f64,
            ins.flushed.len()
        ));
    }
    let orig = std::mem::take(&mut ins.orig);
    let mut dirty: Vec<(u32, PointSet)> = ins.payload.drain().collect();
    drop(ins);
    dirty.sort_by_key(|d| d.0);

    ctx.phase("write changed nodes");
    let n_dirty = dirty.len() as i64;
    let written = AtomicU64::new(0);
    dirty.into_par_iter().try_for_each(|(i, p)| -> Result<()> {
        sink.write_node_payload(i, &p.xyz, &p.attr)?;
        let w = written.fetch_add(1, Ordering::Relaxed) as i64 + 1;
        if w % 64 == 0 {
            ctx.progress(w, n_dirty)?;
        }
        Ok(())
    })?;

    // ── Single-source target: its untouched nodes get Multi attribute blocks ─
    let rewritten = lock(&sink.rewritten).clone();
    let node_count = lock(&sink.descs).len();
    let nodes_rewritten = (0..initial_nodes).filter(|&i| rewritten.get(i).copied().unwrap_or(false) && orig[i] != NO_ORIG).count() as u64;
    if !tgt.is_multi() {
        ctx.phase("convert attributes");
        let todo: Vec<u32> = (0..initial_nodes as u32)
            .filter(|&i| !rewritten.get(i as usize).copied().unwrap_or(false))
            .collect();
        let own = tgt.own_stride() as usize;
        let t_idx = tgt.has_source_index();
        let s0 = strides[0] as usize;
        let total = todo.len() as i64;
        let cnt = AtomicU64::new(0);
        todo.into_par_iter().try_for_each(|i| -> Result<()> {
            let o = orig[i as usize];
            let n = if o == NO_ORIG { 0 } else { tgt.nodes[o as usize].point_count as usize };
            let ad = if n == 0 {
                NodeAttrDesc::default()
            } else {
                let src = tgt.read_attr_block(o)?;
                let src_stride = tgt.header.attr_stride as usize * (!tgt.attr_nodes.is_empty()) as usize;
                let mut block = vec![0u8; 16 + n * s0];
                block[0..4].copy_from_slice(&1u32.to_le_bytes());
                block[12..16].copy_from_slice(&(n as u32).to_le_bytes());
                for p in 0..n {
                    let r = &mut block[16 + p * s0..16 + (p + 1) * s0];
                    let s = &src[p * src_stride..(p + 1) * src_stride];
                    if own != 0 {
                        r[8..8 + own].copy_from_slice(&s[..own]);
                    }
                    if t_idx {
                        r[s0 - 8..].copy_from_slice(&s[own..own + 8]);
                    }
                }
                let off = sink.append(&block)?;
                NodeAttrDesc { attr_offset: off, attr_count: n as u32, block_bytes8: (block.len() / 8) as u32 }
            };
            lock(&sink.attrs)[i as usize] = ad;
            let c = cnt.fetch_add(1, Ordering::Relaxed) as i64 + 1;
            if c % 256 == 0 {
                ctx.progress(c, total)?;
            }
            Ok(())
        })?;
    }

    // ── Blobs ────────────────────────────────────────────────────────────────
    let n_src = entries.len();
    let mut blobs: Vec<OocBlob> = Vec::new();
    let wkts: Vec<&[u8]> = entries.iter().filter_map(|e| e.wkt()).filter(|w| !w.is_empty()).collect();
    if let Some(first) = wkts.first() {
        if wkts.iter().all(|w| w == first) {
            blobs.push(OocBlob { tag: tag::Wkt, flags: 0, data: first.to_vec() });
        }
    }
    let old_manifest = if tgt.is_multi() { tgt.find_json(tag::Manifest, 0) } else { None };
    let now = now_iso_utc();
    let mut history: Vec<Value> = old_manifest
        .as_ref()
        .and_then(|m| m.get("appendHistory"))
        .and_then(|h| h.as_array())
        .cloned()
        .unwrap_or_default();
    history.push(json!({
        "at": now,
        "files": req.srcs.iter().map(|p| json!(p.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default())).collect::<Vec<_>>(),
        "points": added,
    }));
    if let Some(t) = rigid {
        if let Some(h) = history.last_mut() {
            h["transform"] = json!(t.to_matrix().to_vec());
        }
    }
    blobs.push(OocBlob {
        tag: tag::Manifest,
        flags: 0,
        data: json_blob(&json!({
            "sourceFormat": "multi",
            "sourceCount": n_src,
            "sourceFiles": entries.iter().map(|e| json!(e.name)).collect::<Vec<_>>(),
            "importedAt": old_manifest.as_ref().and_then(|m| m.get("importedAt")).cloned().unwrap_or_else(|| json!(now)),
            "importedBy": IMPORTED_BY,
            "appendHistory": history,
        })),
    });
    let multi_info = SourceInfo {
        format: SourceFormat::Multi,
        schema: AttrSchema::Multi,
        attr_stride: lay.l as u32,
        store_source_index: has_index,
        origin,
        source_count: n_src as u32,
        multi_strides: strides.clone(),
        ..Default::default()
    };
    let mut atsc = attr_schema_json(&multi_info);
    atsc["sources"] = Value::Array(entries.iter().map(|e| e.atsc.clone()).collect());
    blobs.push(OocBlob { tag: tag::AttrSchema, flags: 0, data: json_blob(&atsc) });
    for (id, en) in entries.iter().enumerate() {
        for b in &en.blobs {
            blobs.push(OocBlob { tag: b.tag, flags: source_blob_flags(id, b.flags), data: b.data.clone() });
        }
    }
    let list: Vec<Value> = entries
        .iter()
        .enumerate()
        .map(|(id, en)| {
            let mut j = en.json.clone();
            j["id"] = json!(id);
            j["attrStride"] = json!(en.own);
            j["recordStride"] = json!(strides[id]);
            j["sourceIndexOffset"] = json!(if has_index { strides[id] as i64 - 8 } else { -1 });
            j["hasSourceIndex"] = json!(has_index && en.real_index && en.schema != AttrSchema::None);
            j
        })
        .collect();
    blobs.push(OocBlob {
        tag: tag::SourceList,
        flags: 0,
        data: json_blob(&json!({
            "version": 1,
            "layout": "sourceRuns",
            "sourceCount": n_src,
            "sourceIdOffset": 0,
            "sourceIdBytes": 2,
            "sourceRecordOffset": MULTI_RECORD_HEADER,
            "sourceRecordBytes": record_bytes,
            "renderPadIsSourceId": true,
            "origin": origin.to_vec(),
            "sources": list,
        })),
    });

    // ── Index region, blobs, header — and the obsolete data goes ─────────────
    ctx.phase("finalize");
    let mut descs = std::mem::take(&mut *lock(&sink.descs));
    let mut attrs = std::mem::take(&mut *lock(&sink.attrs));
    for (i, nd) in descs.iter_mut().enumerate() {
        nd.self_idx = i as i32;
    }
    let head_end = compact::align(HEADER_BYTES + node_count as u64 * NODE_DESC_BYTES);
    let appended_end = sink.cursor.load(Ordering::Relaxed);
    // Every piece of the result: the node payloads where they are now, and
    // the index pieces still to be written. What none of them covers is
    // obsolete — the old payloads of rewritten nodes, the old attribute
    // blocks of a converted file, the old index — and is compacted away:
    // payloads from the end of the file move into those gaps and the file is
    // cut short. Payloads the grown node table now covers move as well.
    let mut pieces = compact::node_pieces(&descs, &attrs, 0);
    let in_head: u64 = pieces.iter().filter(|p| p.len > 0 && p.src.is_some_and(|o| o < head_end)).map(|p| p.len).sum();
    let table_at = pieces.len();
    pieces.push(Piece { src: None, len: node_count as u64 * NODE_ATTR_BYTES });
    let blob_at = pieces.len();
    for b in &blobs {
        pieces.push(Piece { src: None, len: b.data.len() as u64 });
    }
    let dir_at = pieces.len();
    pieces.push(Piece { src: None, len: blobs.len() as u64 * BLOB_ENTRY_BYTES });
    // What this append wrote may be moved again at no more than its own cost:
    // that lets the last gaps close too (the old index, say, between the old
    // data and the new).
    let plan = compact::plan(head_end, &pieces, appended_end.saturating_sub(start));
    compact::apply(&sink.file, &tmp, &pieces, &plan)?;
    compact::set_node_offsets(&mut descs, &mut attrs, &pieces, &plan);
    if in_head > 0 {
        ctx.info(&format!("append: moved {} KB of payload out of the way of the grown node table", in_head / 1024));
    }

    let io = |e: std::io::Error| format!("I/O error writing {}: {e}", tmp.display());
    let mut table = Vec::with_capacity(node_count * NODE_ATTR_BYTES as usize);
    for a in &attrs {
        a.write_to(&mut table);
    }
    let attr_table_offset = plan.dst[table_at];
    write_at(&sink.file, &table, attr_table_offset).map_err(io)?;
    let mut dir = Vec::new();
    for (k, b) in blobs.iter().enumerate() {
        let off = if b.data.is_empty() { 0 } else { plan.dst[blob_at + k] };
        if !b.data.is_empty() {
            write_at(&sink.file, &b.data, off).map_err(io)?;
        }
        BlobEntry { tag: b.tag, flags: b.flags, offset: off, size: b.data.len() as u64 }.write_to(&mut dir);
    }
    let blob_dir_offset = plan.dst[dir_at];
    write_at(&sink.file, &dir, blob_dir_offset).map_err(io)?;
    let file_end = plan.end;

    let mut gmin = tgt.header.global_bmin;
    let mut gmax = tgt.header.global_bmax;
    for k in 0..3 {
        gmin[k] = gmin[k].min(nbmin[k]);
        gmax[k] = gmax[k].max(nbmax[k]);
    }
    let live_pts: u64 = descs.iter().map(|d| d.point_count as u64).sum();
    if live_pts != total_after {
        return Err(format!("Internal error: the tree holds {live_pts} points, {total_after} expected"));
    }
    let attr_bytes: u64 = attrs.iter().map(|a| a.block_bytes8 as u64 * 8).sum();
    let header = OocHeader {
        total_points: total_after,
        global_bmin: gmin,
        global_bmax: gmax,
        node_count: node_count as u32,
        internal_max: params.internal_max,
        leaf_max: params.leaf_max,
        max_level: params.max_level,
        origin,
        attr_table_offset,
        attr_bytes_total: attr_bytes,
        blob_dir_offset,
        blob_count: blobs.len() as u32,
        attr_schema: AttrSchema::Multi as u32,
        attr_stride: lay.enc_stride() as u32,
        attr_flags: ATTR_FLAG_SOURCE_RUNS | if has_index { ATTR_FLAG_SOURCE_INDEX } else { 0 },
        canon_field_mask: 0,
        source_format: SourceFormat::Multi as u32,
        source_point_rec_len: 0,
        source_point_format: 0,
        source_count: n_src as u32,
    };
    let mut nt = Vec::with_capacity(node_count * NODE_DESC_BYTES as usize);
    for d in &descs {
        d.write_to(&mut nt);
    }
    write_at(&sink.file, &nt, HEADER_BYTES).map_err(io)?;
    // Zero whatever is left between the table and the first payload, so no
    // stale bytes of the old table survive next to the new one.
    let gap = head_end - (HEADER_BYTES + nt.len() as u64);
    if gap > 0 {
        write_at(&sink.file, &vec![0u8; gap as usize], HEADER_BYTES + nt.len() as u64).map_err(io)?;
    }
    write_at(&sink.file, &header.to_bytes(), 0).map_err(io)?;
    sink.file.set_len(file_end).map_err(io)?;
    sink.file.sync_all().map_err(io)?;
    // Every byte accounted for before the result replaces anything.
    let layout = compact::check_layout(&OocFile::open(&tmp)?)?;

    let index_bytes = table.len() as u64 + dir.len() as u64 + blobs.iter().map(|b| b.data.len() as u64).sum::<u64>();
    let summary = AppendSummary {
        points_added: added,
        points_total: total_after,
        nodes_total: node_count as u64,
        nodes_rewritten,
        nodes_added: (node_count - initial_nodes) as u64 + e as u64,
        sources_total: n_src as u32,
        file_bytes: file_end,
        dead_bytes: layout.unused,
        obsolete_removed: (appended_end + index_bytes).saturating_sub(file_end + plan.gap_bytes()),
        moved_bytes: plan.moved,
        mask_carried: old_mask.is_some(),
    };

    // ── Commit: the mask first (to a temp name), then the cloud, then caches ─
    let new_mask_bytes = old_mask.as_ref().map(|m| {
        let mut nodes = std::mem::take(&mut *lock(&sink.new_mask));
        for (i, &o) in orig.iter().enumerate() {
            if o == NO_ORIG || rewritten.get(i).copied().unwrap_or(false) {
                continue;
            }
            if let Some(f) = m.flags(o) {
                nodes.insert(i as u32, f.to_vec());
            }
        }
        PointMask { labels: m.labels.clone(), nodes }.encode(node_count as u32)
    });
    drop(sink);
    let mask_out = sidecar_path(out_path, ".ooc1mask");
    let mask_tmp = sidecar_path(out_path, ".ooc1mask.append.tmp");
    if let Some(b) = &new_mask_bytes {
        write_atomic(&mask_tmp, b)?;
    }
    std::fs::rename(&tmp, out_path).map_err(|e| {
        let _ = std::fs::remove_file(&mask_tmp);
        format!("Cannot replace {}: {e}", out_path.display())
    })?;
    guard.1 = true;
    if new_mask_bytes.is_some() {
        std::fs::rename(&mask_tmp, &mask_out)
            .map_err(|e| format!("The cloud was updated but its mask could not be: {} ({e})", mask_out.display()))?;
    } else if req.output.is_some() {
        // A mask left at the output path describes some other file.
        let _ = std::fs::remove_file(&mask_out);
    }
    for suffix in [".ooc1stats", ".dens"] {
        let _ = std::fs::remove_file(sidecar_path(out_path, suffix));
    }
    if req.output.is_some() && tgt.is_multi() {
        let from = sidecar_path(&req.target, ".ooc1sources");
        if from.exists() {
            let _ = std::fs::copy(&from, sidecar_path(out_path, ".ooc1sources"));
        }
    }
    drop(guard);

    ctx.info(&format!(
        "append: +{} points from {} file(s) → {} points, {} sources; {} of {} existing nodes rewritten, {} added; \
         {} MB file, {} MB of obsolete data removed ({} MB moved), {} bytes unused{}",
        summary.points_added,
        req.srcs.len(),
        summary.points_total,
        summary.sources_total,
        summary.nodes_rewritten,
        n0,
        summary.nodes_added,
        summary.file_bytes >> 20,
        summary.obsolete_removed >> 20,
        summary.moved_bytes >> 20,
        summary.dead_bytes,
        if summary.mask_carried { ", mask carried over" } else { "" }
    ));
    Ok(summary)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn merge_ooc_rebuilds_and_preserves_nested_sources() {
        let dir = tempfile::tempdir().unwrap();
        let ctx = Ctx::default();
        let params = BuildParams { internal_max: 10, leaf_max: 80, max_level: 10 };
        let mut inputs = Vec::new();
        for source in 0..3u8 {
            let path = dir.path().join(format!("{source}.ooc"));
            let indexed = source != 1;
            let info = SourceInfo {
                format: SourceFormat::Las, schema: AttrSchema::RawLas,
                attr_stride: 8, las_record_len: 8, store_source_index: indexed,
                origin: [source as f64 * 1000.0, 0.0, 0.0],
                ..Default::default()
            };
            let mut points = PointSet::with_stride(info.attr_record_stride());
            for i in 0..500u64 {
                let mut record = vec![source; 8];
                if indexed { record.extend_from_slice(&i.to_le_bytes()); }
                points.push(Point3f { x: i as f32 * 0.01, y: (i % 7) as f32, ..Default::default() }, &record);
            }
            octree::build(&path, points, &params, &info, &ctx).unwrap();
            let f = OocFile::open(&path).unwrap();
            let mut labels = vec![0u8; 64 * 36];
            let slot = [5usize, 2, 9][source as usize];
            labels[slot * 36..slot * 36 + 4].copy_from_slice(b"Wall");
            labels[slot * 36 + 32..slot * 36 + 35]
                .copy_from_slice(if source == 1 { &[0, 0, 255] } else { &[255, 0, 0] });
            let mut mask = PointMask { labels, nodes: BTreeMap::new() };
            for node in 0..f.nodes.len() as u32 {
                let flags: Vec<u8> = f.read_points(node).unwrap().iter().map(|p| {
                    let i = (p.x * 100.0).round() as u32;
                    (if i % 3 == 0 { 1 } else { 0 }) |
                    (if i % 5 == 0 { 2 | ((slot as u8) << 2) } else { 0 })
                }).collect();
                mask.nodes.insert(node, flags);
            }
            write_atomic(&sidecar_path(&path, ".ooc1mask"), &mask.encode(f.nodes.len() as u32)).unwrap();
            inputs.push(path);
        }
        for mode in [Mode::InMemory, Mode::Streaming] {
            let first = dir.path().join(format!("first-{mode:?}.ooc"));
            let output = dir.path().join(format!("out-{mode:?}.ooc"));
            let merge = |srcs, dst| crate::merge::run_merge(&MergeRequest {
                srcs, dst, params, store_source_index: false, mode,
            }, &ctx).unwrap();
            merge(inputs[..2].to_vec(), first.clone());
            merge(vec![first, inputs[2].clone()], output.clone());
            let f = OocFile::open(&output).unwrap();
            assert_eq!(f.header.total_points, 1500);
            assert_eq!(f.sources.len(), 3);
            assert!(f.has_source_index());
            assert!(f.sources[0].has_source_index);
            assert!(!f.sources[1].has_source_index);
            assert!(f.sources[2].has_source_index);
            assert!(f.nodes.len() > 1);
            let mask = PointMask::load(&sidecar_path(&output, ".ooc1mask"),
                &f.nodes.iter().map(|n| n.point_count).collect::<Vec<_>>()).unwrap().unwrap();
            assert_eq!(&mask.labels[..4], b"Wall");
            assert_eq!(&mask.labels[32..35], &[255, 0, 0]);
            assert_eq!(&mask.labels[36..44], b"Wall (2)");
            assert_eq!(&mask.labels[68..71], &[0, 0, 255]);
            let mut indices = [Vec::new(), Vec::new(), Vec::new()];
            for node in 0..f.nodes.len() as u32 {
                let pts = f.read_points(node).unwrap();
                let block = f.read_attr_block(node).unwrap();
                let flags = mask.flags(node);
                for (i, (p, (id, off, len))) in pts.iter().zip(f.record_layout(node, &block).unwrap()).enumerate() {
                    let id = id as usize;
                    assert_eq!(p.pad as usize, id);
                    assert_eq!(&block[off + 8..off + 16], &[id as u8; 8]);
                    let world_x = p.x as f64 + f.header.origin[0];
                    assert!(world_x >= id as f64 * 1000.0 - 0.001);
                    assert!(world_x <= id as f64 * 1000.0 + 5.0);
                    let original = ((world_x - id as f64 * 1000.0) * 100.0).round() as u32;
                    let expected = (if original % 3 == 0 { 1 } else { 0 }) |
                        (if original % 5 == 0 { 2 | if id == 1 { 4 } else { 0 } } else { 0 });
                    assert_eq!(flags.map_or(0, |f| f[i]), expected);
                    if id != 1 {
                        indices[id].push(u64::from_le_bytes(block[off + len - 8..off + len].try_into().unwrap()));
                    }
                }
            }
            for id in [0, 2] {
                indices[id].sort_unstable();
                assert_eq!(indices[id], (0..500).collect::<Vec<_>>());
            }
        }
        std::fs::remove_file(sidecar_path(&inputs[2], ".ooc1mask")).unwrap();
        let mixed = dir.path().join("mixed.ooc");
        crate::merge::run_merge(&MergeRequest {
            srcs: vec![inputs[0].clone(), inputs[2].clone()], dst: mixed.clone(), params,
            store_source_index: false, mode: Mode::Streaming,
        }, &ctx).unwrap();
        let f = OocFile::open(&mixed).unwrap();
        let mask = PointMask::load(&sidecar_path(&mixed, ".ooc1mask"),
            &f.nodes.iter().map(|n| n.point_count).collect::<Vec<_>>()).unwrap().unwrap();
        for node in 0..f.nodes.len() as u32 {
            let pts = f.read_points(node).unwrap();
            let flags = mask.flags(node);
            for (i, p) in pts.iter().enumerate() {
                if p.pad == 1 { assert_eq!(flags.map_or(0, |f| f[i]), 0); }
            }
        }
        let cancelled = dir.path().join("cancelled.ooc");
        std::fs::write(&cancelled, b"keep existing output").unwrap();
        let cancel_ctx = Ctx::default().with_progress(Box::new(|_, _| false));
        let cancel_req = MergeRequest {
            srcs: vec![inputs[0].clone(), inputs[2].clone()], dst: cancelled.clone(), params,
            store_source_index: false, mode: Mode::InMemory,
        };
        assert!(crate::merge::run_merge(&cancel_req, &cancel_ctx).is_err());
        assert_eq!(std::fs::read(&cancelled).unwrap(), b"keep existing output");
        assert!(!sidecar_path(&cancelled, ".ooc1mask").exists());
        let bad_mask = sidecar_path(&inputs[2], ".ooc1mask");
        std::fs::write(&bad_mask, b"invalid").unwrap();
        let existing = dir.path().join("existing.ooc");
        std::fs::write(&existing, b"keep existing output").unwrap();
        let bad_req = MergeRequest {
            srcs: vec![inputs[0].clone(), inputs[2].clone()], dst: existing.clone(), params,
            store_source_index: false, mode: Mode::InMemory,
        };
        assert!(crate::merge::run_merge(&bad_req, &ctx).is_err());
        assert_eq!(std::fs::read(&existing).unwrap(), b"keep existing output");
        assert!(!sidecar_path(&existing, ".ooc1mask").exists());
        let original = std::fs::read(&inputs[0]).unwrap();
        let req = MergeRequest {
            srcs: inputs.clone(), dst: inputs[0].clone(), params,
            store_source_index: false, mode: Mode::InMemory,
        };
        assert!(crate::merge::run_merge(&req, &ctx).is_err());
        assert_eq!(std::fs::read(&inputs[0]).unwrap(), original);
    }

    #[test]
    fn parent_bound_is_exact_when_possible() {
        for &(t, b) in &[(0.0f32, 1.0f32), (-50.0, 50.0), (7.0, -2.5), (-12.5, 37.25)] {
            let a = parent_bound(t, b);
            assert_eq!((a + b) * 0.5, t, "t={t} b={b}");
            assert!((a < t) == (b > t));
        }
        // No exact value exists for these; the bound must still lie outside [t, b].
        for &(t, b) in &[(-0.001f32, 5.0f32), (-3.7, 12.25), (2000.001, 1234.567)] {
            let a = parent_bound(t, b);
            assert!((a < t) == (b > t), "t={t} b={b} a={a}");
            assert!(((a + b) * 0.5 - t).abs() <= 1e-5 * t.abs().max(b.abs()));
        }
    }

    #[test]
    fn split_sample_partitions() {
        let mut ps = PointSet::with_stride(8);
        for i in 0..100u64 {
            ps.push(Point3f { x: i as f32, ..Default::default() }, &i.to_le_bytes());
        }
        let mut rng = Mt19937_64::new(1);
        let (a, b) = split_sample(ps, 30, &mut rng);
        assert_eq!(a.len(), 30);
        assert_eq!(b.len(), 70);
        let mut all: Vec<u64> = a.attr.chunks(8).chain(b.attr.chunks(8)).map(|c| u64::from_le_bytes(c.try_into().unwrap())).collect();
        all.sort();
        assert_eq!(all, (0..100).collect::<Vec<_>>());
    }
}
