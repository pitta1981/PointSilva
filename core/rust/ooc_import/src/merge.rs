//! Several LAS / E57 sources merged into one OOC1 file, every point keeping
//! track of which source it came from.
//!
//! The render payload is the usual one octree over all points, in one common
//! local frame: world = local + origin, where the origin is the centre of the
//! union of the sources' world-space boxes. Each source's reader subtracts that
//! origin instead of its own, so no point goes through a second float rounding.
//!
//! Membership is stored twice, for two kinds of consumer:
//!
//!   • Point3f::pad = source id. Free (the byte was always zero) and read by
//!     anything that touches the render payload — selection, classification,
//!     colouring — without opening the attribute stream.
//!
//!   • the attribute record (schema Multi) starts with the source id as u16,
//!     followed by that source's own record exactly as a single-source import
//!     would store it (the raw LAS record, or the canonical E57 record),
//!     rounded up to 8 bytes:
//!
//! ```text
//! [u16 id][6 B zero][source record, pad to 8][u64 source index]?
//! ```
//!
//! so a record is self-describing and an exporter can hand the tail of the
//! record to the existing single-source LAS / E57 writers.
//!
//! While building, records are padded to the longest source's, so the
//! builders keep moving fixed-size records. The writer then regroups each
//! node by source and stores one run per source at its own stride, behind a
//! small run table (ATTR_FLAG_SOURCE_RUNS, see OocWriter::write_multi_node):
//! the file pays no padding.
//!
//! Each source's metadata (LAS header + VLRs, E57 XML, scan headers, images,
//! CRS) is kept verbatim as blobs whose flags carry the source id
//! (source_blob_flags). The SRCL blob lists the sources — file, format,
//! layout, own origin, point count and world box — and is appended after the
//! build, when the actual counts are known.

use crate::ctx::{json_blob, now_iso_utc, Ctx, Result};
use crate::format::*;
use crate::import::{kind_of, peek_bbox, probe, read, should_use_streaming, ImportSummary, Mode, SourceKind};
use crate::meta::{attr_schema_json, IMPORTED_BY};
use crate::streaming::{build_streaming, StreamingInput};
use crate::{las, octree, writer};
use rayon::prelude::*;
use serde_json::{json, Value};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicI64, AtomicUsize, Ordering};
use std::sync::mpsc::sync_channel;

pub struct MergeRequest {
    pub srcs: Vec<PathBuf>,
    pub dst: PathBuf,
    pub params: BuildParams,
    pub store_source_index: bool,
    pub mode: Mode,
}

struct Source {
    path: PathBuf,
    kind: SourceKind,
    info: SourceInfo,
    estimated: i64,
    /// World-space box from the header (or from a bbox pass).
    wmin: [f64; 3],
    wmax: [f64; 3],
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

/// Layout of a Multi record, derived from the sources.
#[derive(Clone, Copy, Debug)]
pub struct MultiLayout {
    /// Bytes reserved for the source record (longest one, rounded up to 8).
    pub record_bytes: u32,
    /// MULTI_RECORD_HEADER + record_bytes: the record without the source index.
    pub stride: u32,
}

pub fn multi_layout(source_strides: impl Iterator<Item = u32>) -> MultiLayout {
    let longest = source_strides.max().unwrap_or(0);
    let record_bytes = (longest + 7) & !7;
    MultiLayout { record_bytes, stride: MULTI_RECORD_HEADER + record_bytes }
}

fn own_record_bytes(info: &SourceInfo) -> u32 {
    if info.schema == AttrSchema::None {
        0
    } else {
        info.attr_stride
    }
}

pub(crate) fn format_name(f: SourceFormat) -> &'static str {
    match f {
        SourceFormat::Las => "LAS",
        SourceFormat::Laz => "LAZ",
        SourceFormat::E57 => "E57",
        SourceFormat::Multi => "multi",
        SourceFormat::Unknown => "unknown",
    }
}

pub(crate) fn schema_name(s: AttrSchema) -> &'static str {
    match s {
        AttrSchema::None => "none",
        AttrSchema::RawLas => "rawLas",
        AttrSchema::CanonicalE57 => "canonicalE57",
        AttrSchema::Multi => "multi",
    }
}

/// Size of one float32 step at the largest local coordinate, i.e. the
/// resolution the merged render payload can still represent.
pub(crate) fn float_resolution(extent: [f64; 3]) -> f64 {
    let half = extent.iter().fold(0f64, |m, &e| m.max(e * 0.5));
    if half <= 0.0 {
        return 0.0;
    }
    let v = half as f32;
    let next = f32::from_bits(v.to_bits() + 1);
    (next - v) as f64
}

/// Reads every source in turn, in the common frame, and hands the caller
/// Multi-layout batches. `stats` gets each source's actual point count and
/// local box.
fn read_all(
    sources: &[Source],
    origin: [f64; 3],
    layout: MultiLayout,
    store_index: bool,
    total_estimate: i64,
    ctx: &Ctx,
    stats: &mut [Stats],
    cb: &mut dyn FnMut(PointSet, i64) -> Result<()>,
) -> Result<()> {
    let stride = (layout.stride + if store_index { 8 } else { 0 }) as usize;
    let idx_at = layout.stride as usize;
    let rec_at = MULTI_RECORD_HEADER as usize;
    for s in stats.iter_mut() {
        *s = Stats::default();
    }
    // The sources are decoded concurrently — an E57 decodes on one core, so
    // with several files the reading scales with the files. The batches are
    // consumed in a fixed order that does not depend on how the workers are
    // scheduled: round-robin over a window of the `workers` lowest sources that
    // are not finished, one batch from each in turn; a source that ends is
    // replaced, at the end of the window, by the next one. (Consuming source 0
    // to the end before source 1 would leave all but one worker waiting on
    // their full queues.) Within a source the order is its own, so the stored
    // source indices and every per-source guarantee are unchanged. Each source
    // has a small bounded queue, so a worker that gets ahead waits instead of
    // buffering its file.
    enum Msg {
        Batch(PointSet),
        Done,
        Fail(String),
    }
    let n_src = sources.len();
    let workers = std::env::var("OOC_MERGE_READERS")
        .ok()
        .and_then(|v| v.parse::<usize>().ok())
        .unwrap_or(ctx.threads.max(1))
        .clamp(1, n_src);
    let next = AtomicUsize::new(0);
    let stop = AtomicBool::new(false);
    let (txs, rxs): (Vec<_>, Vec<_>) = (0..n_src).map(|_| sync_channel::<Msg>(2)).unzip();
    let infos: Vec<SourceInfo> = sources
        .iter()
        .map(|s| {
            let mut i = s.info.clone();
            i.read_origin = Some(origin);
            i
        })
        .collect();
    let mut counters = vec![0u64; n_src];

    std::thread::scope(|scope| -> Result<()> {
        for _ in 0..workers {
            scope.spawn(|| loop {
                let id = next.fetch_add(1, Ordering::SeqCst);
                if id >= n_src || stop.load(Ordering::Relaxed) {
                    break;
                }
                let tx = &txs[id];
                let r = read(&sources[id].path, &infos[id], ctx, &mut |batch: PointSet, _| {
                    tx.send(Msg::Batch(batch)).map_err(|_| "merge stopped".to_string())
                });
                let _ = tx.send(match r {
                    Ok(()) => Msg::Done,
                    Err(e) => Msg::Fail(e),
                });
            });
        }

        let rxs = rxs;
        let outcome = (|| -> Result<()> {
            // One source's batch → Multi layout → the builder.
            let mut consume = |id: usize, batch: PointSet| -> Result<usize> {
                let info = &infos[id];
                let sub_stride = info.attr_record_stride() as usize;
                let own = own_record_bytes(info) as usize;
                let sub_has_index = info.store_source_index && info.schema != AttrSchema::None;
                let id16 = (id as u16).to_le_bytes();
                let pad = id as u8;
                let st = &mut stats[id];
                if batch.stride as usize != sub_stride || !batch.is_consistent() {
                    return Err(format!(
                        "Reader for {} emitted attribute records of the wrong size",
                        sources[id].path.display()
                    ));
                }
                let n = batch.len();
                let mut out = PointSet::with_stride(stride as u32);
                out.xyz = batch.xyz;
                for p in &mut out.xyz {
                    p.pad = pad;
                    let v = [p.x, p.y, p.z];
                    for k in 0..3 {
                        if v[k] < st.lmin[k] {
                            st.lmin[k] = v[k];
                        }
                        if st.lmax[k] < v[k] {
                            st.lmax[k] = v[k];
                        }
                    }
                }
                out.attr
                    .try_reserve_exact(n * stride)
                    .map_err(|_| "Out of memory while reading".to_string())?;
                out.attr.resize(n * stride, 0);
                let base = counters[id];
                let sub = &batch.attr;
                out.attr.par_chunks_exact_mut(stride).enumerate().for_each(|(i, rec)| {
                    rec[0..2].copy_from_slice(&id16);
                    if own != 0 {
                        let from = &sub[i * sub_stride..i * sub_stride + own];
                        rec[rec_at..rec_at + own].copy_from_slice(from);
                    }
                    if store_index {
                        let ix: [u8; 8] = if sub_has_index {
                            let mut b = [0u8; 8];
                            b.copy_from_slice(&sub[i * sub_stride + own..i * sub_stride + own + 8]);
                            b
                        } else {
                            (base + i as u64).to_le_bytes()
                        };
                        rec[idx_at..idx_at + 8].copy_from_slice(&ix);
                    }
                });
                counters[id] += n as u64;
                st.count += n as u64;
                cb(out, total_estimate)?;
                Ok(n)
            };
            let mut seen = vec![0u64; n_src];

            let mut window: Vec<usize> = (0..workers).collect();
            let mut next_id = workers;
            let mut announced = String::new();
            while !window.is_empty() {
                let label = if window.len() == 1 {
                    format!("read source {}", window[0] + 1)
                } else {
                    format!("read source {}–{}", window[0] + 1, window[window.len() - 1] + 1)
                };
                if label != announced {
                    ctx.phase(&label);
                    announced = label;
                }
                let mut finished: Vec<usize> = Vec::new();
                for &id in &window {
                    match rxs[id].recv() {
                        Ok(Msg::Batch(batch)) => seen[id] += consume(id, batch)? as u64,
                        Ok(Msg::Done) => finished.push(id),
                        Ok(Msg::Fail(e)) => return Err(e),
                        Err(_) => {
                            return Err(format!("{}: reader stopped unexpectedly", sources[id].path.display()))
                        }
                    }
                }
                for id in finished {
                    if seen[id] == 0 {
                        return Err(format!("{} contains no points", sources[id].path.display()));
                    }
                    ctx.info(&format!(
                        "merge: source {} of {} read: {} points — {}",
                        id + 1,
                        n_src,
                        seen[id],
                        sources[id].path.display()
                    ));
                    window.retain(|&w| w != id);
                    if next_id < n_src {
                        window.push(next_id);
                        next_id += 1;
                    }
                }
            }
            Ok(())
        })();
        if outcome.is_err() {
            // Wake the workers blocked on a full queue, so the scope can end.
            stop.store(true, Ordering::Relaxed);
            drop(rxs);
        }
        outcome
    })
}

pub fn run_merge(req: &MergeRequest, ctx: &Ctx) -> Result<ImportSummary> {
    if req.srcs.is_empty() {
        return Err("No source files to merge".into());
    }
    if req.srcs.len() > MAX_SOURCES {
        return Err(format!(
            "Too many sources: {} (a merged file holds at most {MAX_SOURCES})",
            req.srcs.len()
        ));
    }
    {
        let mut seen: Vec<PathBuf> = Vec::new();
        for p in &req.srcs {
            let c = std::fs::canonicalize(p).unwrap_or_else(|_| p.clone());
            if seen.contains(&c) {
                return Err(format!("{} is listed twice", p.display()));
            }
            if std::fs::canonicalize(&req.dst).ok().as_ref() == Some(&c) {
                return Err(format!("The output would overwrite the source {}", p.display()));
            }
            seen.push(c);
        }
    }
    validate_build_params(&req.params).map_err(|e| format!("Invalid build parameters: {e}"))?;
    let pool = rayon::ThreadPoolBuilder::new()
        .num_threads(ctx.threads.max(1))
        .thread_name(|i| format!("ooc-build-{i}"))
        .build()
        .map_err(|e| format!("Cannot start the worker pool: {e}"))?;

    pool.install(|| {
        let is_ooc = |p: &PathBuf| p.extension().is_some_and(|e| e.eq_ignore_ascii_case("ooc"));
        if req.srcs.iter().all(is_ooc) {
            crate::append::rebuild_ooc_merge(req, ctx)
        } else if req.srcs.iter().any(is_ooc) {
            Err("OOC files cannot be mixed with LAS/E57 files in a merge".into())
        } else {
            merge_in_pool(req, ctx)
        }
    })
}

fn merge_in_pool(req: &MergeRequest, ctx: &Ctx) -> Result<ImportSummary> {
    // ── Probe every source ───────────────────────────────────────────────────
    //   Headers first, all sources at once (an E57's XML and images make this
    //   the slow part with many files), then one bounding-box pass per source
    //   whose header has no usable box — again all at once, each on its own
    //   worker: decoding an E57 is single-threaded, so the passes of several
    //   files overlap almost perfectly.
    ctx.phase("probe sources");
    struct Probed {
        source: Source,
        needs_bbox: bool,
    }
    let probed: Vec<Probed> = req
        .srcs
        .par_iter()
        .map(|path| -> Result<Probed> {
            ctx.check_cancel()?;
            let kind = kind_of(path).ok_or_else(|| format!("Unsupported format: {}", path.display()))?;
            let info = probe(path, req.store_source_index, ctx)?;
            let bb = peek_bbox(path);
            let finite = bb.bmin.iter().chain(bb.bmax.iter()).all(|v| v.is_finite());
            let mut s = Source {
                path: path.clone(),
                kind,
                info,
                estimated: bb.estimated_points.max(0),
                wmin: [f64::INFINITY; 3],
                wmax: [f64::NEG_INFINITY; 3],
            };
            // The header box is relative to the source's own origin, which is the
            // one probe() reports — except for an E57 whose metadata could not be
            // projected (schema None, origin 0): that one gets a bbox pass.
            let usable = bb.valid
                && finite
                && s.info.schema != AttrSchema::None
                && std::env::var_os("OOC_FORCE_BBOX_PASS").is_none();
            if usable {
                for k in 0..3 {
                    s.wmin[k] = bb.bmin[k] as f64 + s.info.origin[k];
                    s.wmax[k] = bb.bmax[k] as f64 + s.info.origin[k];
                }
            }
            Ok(Probed { source: s, needs_bbox: !usable })
        })
        .collect::<Result<Vec<_>>>()?;

    let bbox_total: i64 = probed.iter().filter(|p| p.needs_bbox).map(|p| p.source.estimated).sum();
    let bbox_done = AtomicI64::new(0);
    let sources: Vec<Source> = probed
        .into_par_iter()
        .map(|p| -> Result<Source> {
            let mut s = p.source;
            if !p.needs_bbox {
                return Ok(s);
            }
            ctx.warn(&format!(
                "{} has no usable bounding box in its header; computing it with an extra read pass",
                s.path.display()
            ));
            ctx.phase("bbox pass");
            let mut info = s.info.clone();
            info.read_origin = Some(info.origin);
            let mut mn = [f32::INFINITY; 3];
            let mut mx = [f32::NEG_INFINITY; 3];
            let mut n: i64 = 0;
            read(&s.path, &info, ctx, &mut |batch: PointSet, _| {
                for p in &batch.xyz {
                    let v = [p.x, p.y, p.z];
                    for k in 0..3 {
                        mn[k] = mn[k].min(v[k]);
                        mx[k] = mx[k].max(v[k]);
                    }
                }
                n += batch.len() as i64;
                let d = bbox_done.fetch_add(batch.len() as i64, Ordering::Relaxed) + batch.len() as i64;
                ctx.progress(d.min(bbox_total), bbox_total)
            })?;
            if n == 0 || !mn.iter().chain(mx.iter()).all(|v| v.is_finite()) {
                return Err(format!("{} contains no points with finite coordinates", s.path.display()));
            }
            for k in 0..3 {
                s.wmin[k] = mn[k] as f64 + info.origin[k];
                s.wmax[k] = mx[k] as f64 + info.origin[k];
            }
            if s.estimated == 0 {
                s.estimated = n;
            }
            Ok(s)
        })
        .collect::<Result<Vec<_>>>()?;

    // ── Common frame ─────────────────────────────────────────────────────────
    let mut wmin = [f64::INFINITY; 3];
    let mut wmax = [f64::NEG_INFINITY; 3];
    for s in &sources {
        for k in 0..3 {
            wmin[k] = wmin[k].min(s.wmin[k]);
            wmax[k] = wmax[k].max(s.wmax[k]);
        }
    }
    let origin = [(wmin[0] + wmax[0]) * 0.5, (wmin[1] + wmax[1]) * 0.5, (wmin[2] + wmax[2]) * 0.5];
    let extent = [wmax[0] - wmin[0], wmax[1] - wmin[1], wmax[2] - wmin[2]];
    let res = float_resolution(extent);
    ctx.info(&format!(
        "merge: {} sources, extent {:.3} × {:.3} × {:.3} m, common origin ({:.3}, {:.3}, {:.3}), float32 step {:.2e} m",
        sources.len(),
        extent[0],
        extent[1],
        extent[2],
        origin[0],
        origin[1],
        origin[2],
        res
    ));
    if res > 0.001 {
        ctx.warn(&format!(
            "The merged sources span {:.0} m: at that extent the render coordinates resolve only {:.1} mm. \
             Are all sources in the same coordinate system? (Stored attributes keep full precision.)",
            extent.iter().fold(0f64, |m, &e| m.max(e)),
            res * 1000.0
        ));
    }

    // CRS: one global WKT only when every source that declares one agrees.
    let wkts: Vec<&str> =
        sources.iter().map(|s| s.info.crs_wkt.as_str()).filter(|w| !w.is_empty()).collect();
    let global_wkt = match wkts.first() {
        Some(first) if wkts.iter().all(|w| w == first) => {
            if wkts.len() < sources.len() {
                ctx.warn("Some sources declare no coordinate system; using the one the others declare");
            }
            first.to_string()
        }
        Some(_) => {
            ctx.warn(
                "The sources declare different coordinate systems; points are merged as given, \
                 without reprojection, and no global CRS is recorded (each source keeps its own)",
            );
            String::new()
        }
        None => String::new(),
    };

    // ── Combined source description ──────────────────────────────────────────
    let layout = multi_layout(sources.iter().map(|s| own_record_bytes(&s.info)));
    let mut multi = SourceInfo {
        format: SourceFormat::Multi,
        schema: AttrSchema::Multi,
        attr_stride: layout.stride,
        store_source_index: req.store_source_index,
        origin,
        source_count: sources.len() as u32,
        multi_strides: sources
            .iter()
            .map(|s| multi_source_stride(own_record_bytes(&s.info), req.store_source_index))
            .collect(),
        ..Default::default()
    };
    if !global_wkt.is_empty() {
        // First in the directory, so a reader asking for "the" WKT finds the
        // global one before any per-source copy.
        multi.blobs.push(OocBlob { tag: tag::Wkt, flags: 0, data: global_wkt.into_bytes() });
    }
    let names: Vec<Value> = sources
        .iter()
        .map(|s| json!(s.path.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default()))
        .collect();
    multi.blobs.push(OocBlob {
        tag: tag::Manifest,
        flags: 0,
        data: json_blob(&json!({
            "sourceFormat": "multi",
            "sourceCount": sources.len(),
            "sourceFiles": names,
            "importedAt": now_iso_utc(),
            "importedBy": IMPORTED_BY,
        })),
    });
    let mut schema = attr_schema_json(&multi);
    schema["sources"] = Value::Array(sources.iter().map(|s| attr_schema_json(&s.info)).collect());
    multi.blobs.push(OocBlob { tag: tag::AttrSchema, flags: 0, data: json_blob(&schema) });
    for (id, s) in sources.iter().enumerate() {
        for b in &s.info.blobs {
            if b.flags > 0xFFFF {
                return Err(format!("{}: blob sub-index {} too large to merge", s.path.display(), b.flags));
            }
            multi.blobs.push(OocBlob { tag: b.tag, flags: source_blob_flags(id, b.flags), data: b.data.clone() });
        }
        if !s.info.crs_wkt.is_empty() {
            multi.blobs.push(OocBlob {
                tag: tag::Wkt,
                flags: source_blob_flags(id, 0),
                data: s.info.crs_wkt.as_bytes().to_vec(),
            });
        }
    }

    let total_estimate: i64 = sources.iter().map(|s| s.estimated).sum();
    let rec_stride = multi.attr_record_stride();
    let streaming = match req.mode {
        Mode::Streaming => true,
        Mode::InMemory => false,
        Mode::Auto => should_use_streaming(
            &BboxInfo { valid: true, estimated_points: total_estimate, ..Default::default() },
            16 + rec_stride,
            ctx.available_memory,
        ),
    };
    ctx.info(&format!(
        "merge: ~{} points, {} B/point attributes (source record {} B), {}",
        total_estimate,
        rec_stride,
        layout.record_bytes,
        if streaming { "streaming build" } else { "in-memory build" }
    ));

    // ── Read + build ─────────────────────────────────────────────────────────
    let mut stats = vec![Stats::default(); sources.len()];
    let summary = if streaming {
        let bmin = [
            (wmin[0] - origin[0]) as f32,
            (wmin[1] - origin[1]) as f32,
            (wmin[2] - origin[2]) as f32,
        ];
        let bmax = [
            (wmax[0] - origin[0]) as f32,
            (wmax[1] - origin[1]) as f32,
            (wmax[2] - origin[2]) as f32,
        ];
        let srcs_ref = &sources;
        let stats_ref = &mut stats;
        let mut reader = |cb: &mut dyn FnMut(PointSet, i64) -> Result<()>| {
            read_all(srcs_ref, origin, layout, req.store_source_index, total_estimate, ctx, stats_ref, cb)
        };
        // The planning prescan exists for uncompressed LAS only; chained over
        // every source when they all are.
        let all_las = sources.iter().all(|s| s.kind == SourceKind::Las && s.info.format == SourceFormat::Las);
        let mut prescan_fn = |cb: &mut dyn FnMut(&[Point3f])| -> Result<bool> {
            let mut complete = true;
            let mut n: i64 = 0;
            for s in srcs_ref {
                complete &= las::prescan_with_origin(&s.path, Some(origin), &mut |pts: &[Point3f]| {
                    n += pts.len() as i64;
                    let _ = ctx.progress(n.min(total_estimate.max(0)), total_estimate);
                    cb(pts)
                })?;
            }
            Ok(complete)
        };
        let prescan: Option<&mut crate::streaming::PrescanFn<'_>> =
            if all_las { Some(&mut prescan_fn) } else { None };
        build_streaming(
            &req.dst,
            bmin,
            bmax,
            StreamingInput { reader: &mut reader, decoder: None, prescan },
            &req.params,
            &multi,
            ctx,
        )?
    } else {
        ctx.phase("read");
        let mut all = PointSet::with_stride(rec_stride);
        if total_estimate > 0 {
            let file_bytes: u64 = sources.iter().map(|s| std::fs::metadata(&s.path).map(|m| m.len()).unwrap_or(0)).sum();
            let n = (total_estimate as u64).min(file_bytes) as usize;
            all.xyz.try_reserve(n).map_err(|_| "Not enough memory for an in-memory build".to_string())?;
            all.attr
                .try_reserve(n * rec_stride as usize)
                .map_err(|_| "Not enough memory for an in-memory build".to_string())?;
        }
        let mut done: i64 = 0;
        read_all(&sources, origin, layout, req.store_source_index, total_estimate, ctx, &mut stats, &mut |batch, total| {
            done += batch.len() as i64;
            all.xyz.try_reserve(batch.xyz.len()).map_err(|_| "Out of memory while reading".to_string())?;
            all.attr.try_reserve(batch.attr.len()).map_err(|_| "Out of memory while reading".to_string())?;
            all.extend(batch);
            ctx.progress(done, total)
        })?;
        if all.is_empty() {
            return Err("The sources contain no points".into());
        }
        octree::build(&req.dst, all, &req.params, &multi, ctx)?
    };

    // ── Source list, now that the counts are known ───────────────────────────
    ctx.phase("source list");
    let list: Vec<Value> = sources
        .iter()
        .zip(stats.iter())
        .enumerate()
        .map(|(id, (s, st))| {
            let world = |v: [f32; 3]| -> Value {
                json!([v[0] as f64 + origin[0], v[1] as f64 + origin[1], v[2] as f64 + origin[2]])
            };
            let md = std::fs::metadata(&s.path).ok();
            let abs = std::fs::canonicalize(&s.path).unwrap_or_else(|_| s.path.clone());
            json!({
                "id": id,
                "file": s.path.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default(),
                "path": abs.to_string_lossy(),
                "sourceBytes": md.map(|m| m.len()).unwrap_or(0),
                "format": format_name(s.info.format),
                "formatId": s.info.format as u32,
                "schema": schema_name(s.info.schema),
                "schemaId": s.info.schema as u32,
                "attrStride": own_record_bytes(&s.info),
                "recordStride": multi.multi_strides[id],
                "sourceIndexOffset": if req.store_source_index { multi.multi_strides[id] as i64 - 8 } else { -1 },
                "canonFieldMask": s.info.canon_field_mask,
                "lasRecordLen": s.info.las_record_len,
                "lasPointFormat": s.info.las_point_format,
                "hasSourceIndex": req.store_source_index && s.info.schema != AttrSchema::None,
                "hasCrs": !s.info.crs_wkt.is_empty(),
                "ownOrigin": s.info.origin.to_vec(),
                "pointCount": st.count,
                "bboxMin": world(st.lmin),
                "bboxMax": world(st.lmax),
            })
        })
        .collect();
    let srcl = json!({
        "version": 1,
        "layout": "sourceRuns",
        "sourceCount": sources.len(),
        "sourceIdOffset": 0,
        "sourceIdBytes": 2,
        "sourceRecordOffset": MULTI_RECORD_HEADER,
        "sourceRecordBytes": layout.record_bytes,
        "renderPadIsSourceId": true,
        "origin": origin.to_vec(),
        "sources": list,
    });
    writer::append_blobs(&req.dst, &[OocBlob { tag: tag::SourceList, flags: 0, data: json_blob(&srcl) }])?;
    let file_bytes = std::fs::metadata(&req.dst).map(|m| m.len()).unwrap_or(summary.file_bytes);

    for (id, (s, st)) in sources.iter().zip(stats.iter()).enumerate() {
        ctx.info(&format!("merge: source {id} = {} ({} points)", s.path.display(), st.count));
    }
    Ok(ImportSummary { points: summary.points, nodes: summary.nodes, file_bytes, streaming })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn layout_pads_to_eight() {
        let l = multi_layout([26u32, 40].into_iter());
        assert_eq!(l.record_bytes, 40);
        assert_eq!(l.stride, 48);
        let l = multi_layout([26u32, 34].into_iter());
        assert_eq!(l.record_bytes, 40);
        let l = multi_layout([0u32, 0].into_iter());
        assert_eq!(l.stride, MULTI_RECORD_HEADER);
    }

    #[test]
    fn blob_flags_keep_sub_index() {
        assert_eq!(source_blob_flags(0, 0), 0x1_0000);
        assert_eq!(source_blob_flags(3, 7), 0x4_0007);
    }

    #[test]
    fn resolution_grows_with_extent() {
        assert!(float_resolution([100.0, 100.0, 10.0]) < 1e-5);
        assert!(float_resolution([200_000.0, 1.0, 1.0]) > 1e-3);
    }
}
