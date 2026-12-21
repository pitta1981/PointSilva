//! End-to-end import: probe the source, pick in-memory or streaming, read,
//! build, write.

use crate::ctx::{Ctx, Result};
use crate::format::*;
use crate::spill::DecodeFn;
use crate::streaming::{build_streaming, StreamingInput};
use crate::{e57, las, octree};
use std::path::{Path, PathBuf};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SourceKind {
    Las,
    E57,
}

/// The formats this importer handles (LAZ stays with the C++ laz-perf path).
pub fn kind_of(path: &Path) -> Option<SourceKind> {
    let ext = path.extension()?.to_string_lossy().to_ascii_lowercase();
    match ext.as_str() {
        "las" => Some(SourceKind::Las),
        "e57" => Some(SourceKind::E57),
        _ => None,
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Streaming when an in-memory build would not fit (CloudReader::shouldUseStreaming).
    Auto,
    InMemory,
    Streaming,
}

pub struct ImportRequest {
    pub src: PathBuf,
    pub dst: PathBuf,
    pub params: BuildParams,
    pub store_source_index: bool,
    pub mode: Mode,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct ImportSummary {
    pub points: u64,
    pub nodes: u64,
    pub file_bytes: u64,
    pub streaming: bool,
}

pub fn peek_bbox(path: &Path) -> BboxInfo {
    match kind_of(path) {
        Some(SourceKind::Las) => las::peek_bbox(path),
        Some(SourceKind::E57) => e57::peek_bbox(path),
        None => BboxInfo::default(),
    }
}

/// Everything the source knows about itself (CloudReader::probeSource).
pub fn probe(path: &Path, store_source_index: bool, ctx: &Ctx) -> Result<SourceInfo> {
    match kind_of(path) {
        Some(SourceKind::Las) => las::probe(path, store_source_index, ctx),
        Some(SourceKind::E57) => match e57::probe(path, store_source_index, ctx) {
            Ok(s) => Ok(s),
            Err(e) => {
                // As the C++ importer: an E57 whose metadata cannot be
                // projected still imports, geometry only.
                ctx.warn(&format!("probeE57 failed: {e} — importing geometry only"));
                Ok(SourceInfo::default())
            }
        },
        None => Err(format!("Unsupported format: {}", path.display())),
    }
}

pub fn read(path: &Path, src: &SourceInfo, ctx: &Ctx, cb: &mut dyn FnMut(PointSet, i64) -> Result<()>) -> Result<()> {
    match kind_of(path) {
        Some(SourceKind::Las) => las::read(path, src, ctx, cb),
        Some(SourceKind::E57) => e57::read(path, src, ctx, cb),
        None => Err(format!("Unsupported format: {}", path.display())),
    }
}

/// CloudReader::shouldUseStreaming.
pub fn should_use_streaming(bbox: &BboxInfo, bytes_per_point: u32, available_memory: i64) -> bool {
    if !bbox.valid {
        return false;
    }
    const FALLBACK_THRESHOLD_BYTES: i64 = 1_500_000_000;
    const MEMORY_SAFETY_FACTOR: f64 = 0.5;
    let needed = bbox.estimated_points.saturating_mul(bytes_per_point as i64);
    let budget = if available_memory > 0 {
        (available_memory as f64 * MEMORY_SAFETY_FACTOR) as i64
    } else {
        FALLBACK_THRESHOLD_BYTES
    };
    needed > budget
}

pub fn run_import(req: &ImportRequest, ctx: &Ctx) -> Result<ImportSummary> {
    let kind = kind_of(&req.src).ok_or_else(|| format!("Unsupported format: {}", req.src.display()))?;
    validate_build_params(&req.params).map_err(|e| format!("Invalid build parameters: {e}"))?;
    let pool = rayon::ThreadPoolBuilder::new()
        .num_threads(ctx.threads.max(1))
        .thread_name(|i| format!("ooc-build-{i}"))
        .build()
        .map_err(|e| format!("Cannot start the worker pool: {e}"))?;

    pool.install(|| {
        ctx.phase("probe source");
        let src = probe(&req.src, req.store_source_index, ctx)?;
        ctx.phase("peek bbox");
        let bbox = peek_bbox(&req.src);
        let stride = src.attr_record_stride();
        let streaming = match req.mode {
            Mode::Streaming => true,
            Mode::InMemory => false,
            Mode::Auto => should_use_streaming(&bbox, 16 + stride, ctx.available_memory),
        };

        let mut bbox = bbox;
        let summary = if streaming {
            let finite = bbox.bmin.iter().chain(bbox.bmax.iter()).all(|v| v.is_finite());
            if !bbox.valid || !finite {
                // An E57 scan may omit cartesianBounds, leaving the header box
                // at ±DBL_MAX: planning on that gives NaN octant boxes and a
                // degenerate tree (the C++ builder does exactly that). One
                // extra pass over the points gives the real box instead.
                ctx.warn("The source header has no finite bounding box; computing it with an extra read pass");
                ctx.phase("bbox pass");
                let mut mn = [f32::INFINITY; 3];
                let mut mx = [f32::NEG_INFINITY; 3];
                let mut n: i64 = 0;
                read(&req.src, &src, ctx, &mut |batch: PointSet, _| {
                    for p in &batch.xyz {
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
                    n += batch.len() as i64;
                    ctx.progress(n.min(bbox.estimated_points.max(n)), bbox.estimated_points)
                })?;
                if n == 0 || !mn.iter().chain(mx.iter()).all(|v| v.is_finite()) {
                    return Err("The source contains no points with finite coordinates".into());
                }
                bbox = BboxInfo { bmin: mn, bmax: mx, estimated_points: n, valid: true };
            }
            let path = req.src.clone();
            let src_ref = &src;
            let mut reader = |cb: &mut dyn FnMut(PointSet, i64) -> Result<()>| read(&path, src_ref, ctx, cb);
            let las_dec = if kind == SourceKind::Las { las::point_decoder(&req.src, &src) } else { None };
            let dec_fn = las_dec.as_ref().map(|d| move |r: &[u8]| d.decode(r));
            let decoder: Option<DecodeFn<'_>> = dec_fn.as_ref().map(|f| f as DecodeFn<'_>);
            let ppath = req.src.clone();
            let est = bbox.estimated_points;
            let mut prescan_fn = |cb: &mut dyn FnMut(&[Point3f])| {
                let mut n: i64 = 0;
                las::prescan(&ppath, &mut |pts: &[Point3f]| {
                    n += pts.len() as i64;
                    let _ = ctx.progress(n.min(est.max(0)), est);
                    cb(pts)
                })
            };
            let prescan: Option<&mut crate::streaming::PrescanFn<'_>> =
                if kind == SourceKind::Las && src.format == SourceFormat::Las { Some(&mut prescan_fn) } else { None };
            build_streaming(
                &req.dst,
                bbox.bmin,
                bbox.bmax,
                StreamingInput { reader: &mut reader, decoder, prescan },
                &req.params,
                &src,
                ctx,
            )?
        } else {
            ctx.phase("read");
            let mut all = PointSet::with_stride(stride);
            // Reserve from the header's count, bounded by what the file could
            // actually hold, and fail cleanly if the memory is not there.
            if bbox.estimated_points > 0 {
                let file_len = std::fs::metadata(&req.src).map(|m| m.len()).unwrap_or(0);
                let n = (bbox.estimated_points as u64).min(file_len) as usize;
                all.xyz.try_reserve(n).map_err(|_| "Not enough memory for an in-memory build".to_string())?;
                all.attr
                    .try_reserve(n * stride as usize)
                    .map_err(|_| "Not enough memory for an in-memory build".to_string())?;
            }
            let mut done: i64 = 0;
            read(&req.src, &src, ctx, &mut |batch: PointSet, total: i64| {
                if batch.stride != stride || !batch.is_consistent() {
                    return Err("Reader emitted attribute records of the wrong size".into());
                }
                done += batch.len() as i64;
                all.xyz.try_reserve(batch.xyz.len()).map_err(|_| "Out of memory while reading".to_string())?;
                all.attr.try_reserve(batch.attr.len()).map_err(|_| "Out of memory while reading".to_string())?;
                all.extend(batch);
                ctx.progress(done, total)
            })?;
            if all.is_empty() {
                return Err("The source contains no points".into());
            }
            octree::build(&req.dst, all, &req.params, &src, ctx)?
        };
        Ok(ImportSummary {
            points: summary.points,
            nodes: summary.nodes,
            file_bytes: summary.file_bytes,
            streaming,
        })
    })
}
