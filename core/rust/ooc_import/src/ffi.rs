//! C ABI for the C++ application (see include/ooc_import.h).
//!
//! This is the only module allowed to use `unsafe`, and only for what a C
//! boundary cannot avoid: reading C strings and the parameter struct the
//! caller passes, writing the result struct, and invoking its callbacks.
//! Everything behind it is safe Rust. Panics are caught here and returned as
//! an error message, so a bug in the importer can fail an import but never
//! unwind into C++ or take the application down.
#![allow(unsafe_code)]

use crate::ctx::{Ctx, LogLevel};
use crate::format::BuildParams;
use crate::import::{kind_of, peek_bbox, probe, run_import, ImportRequest, ImportSummary, Mode};
use crate::append::{run_append, AppendRequest};
use crate::merge::{run_merge, MergeRequest};
use std::ffi::{c_char, c_void, CStr, CString};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::path::PathBuf;

#[repr(C)]
pub struct OocRsProbe {
    pub format: u32,
    pub schema: u32,
    pub attr_stride: u32,
    pub canon_field_mask: u32,
    pub las_record_len: u32,
    pub las_point_format: u32,
    pub estimated_points: i64,
    pub bbox_min: [f32; 3],
    pub bbox_max: [f32; 3],
    pub bbox_valid: i32,
    pub has_crs: i32,
    pub origin: [f64; 3],
}

pub type ProgressCb = Option<extern "C" fn(user: *mut c_void, done: i64, total: i64) -> i32>;
pub type LogCb = Option<extern "C" fn(user: *mut c_void, level: i32, msg: *const c_char)>;
pub type PhaseCb = Option<extern "C" fn(user: *mut c_void, phase: *const c_char)>;

#[repr(C)]
pub struct OocRsImportParams {
    pub src_path: *const c_char,
    pub dst_path: *const c_char,
    pub internal_max: u32,
    pub leaf_max: u32,
    pub max_level: u32,
    pub store_source_index: i32,
    /// 0 = auto, 1 = in-memory, 2 = streaming
    pub mode: i32,
    pub threads: i32,
    pub file_limit: i32,
    pub available_memory: i64,
    pub reclaimable_memory: i64,
    pub user: *mut c_void,
    pub progress: ProgressCb,
    pub log: LogCb,
    pub phase: PhaseCb,
}

#[repr(C)]
pub struct OocRsImportResult {
    pub points: u64,
    pub nodes: u64,
    pub file_bytes: u64,
    pub streaming: i32,
    pub error: [c_char; 1024],
}

/// The caller's opaque pointer. The C++ side guarantees its callbacks are
/// thread-safe (they forward to qInfo and atomics), which is what makes
/// sharing it across the worker threads sound.
#[derive(Clone, Copy)]
struct UserPtr(*mut c_void);
unsafe impl Send for UserPtr {}
unsafe impl Sync for UserPtr {}

unsafe fn c_path(p: *const c_char) -> Result<PathBuf, String> {
    if p.is_null() {
        return Err("null path".into());
    }
    // SAFETY: the caller passes a NUL-terminated string valid for this call.
    let s = unsafe { CStr::from_ptr(p) };
    Ok(PathBuf::from(s.to_str().map_err(|_| "path is not valid UTF-8".to_string())?))
}

fn write_c_string(dst: &mut [c_char], msg: &str) {
    if dst.is_empty() {
        return;
    }
    let mut end = msg.len().min(dst.len() - 1);
    while !msg.is_char_boundary(end) {
        end -= 1;
    }
    for (d, b) in dst.iter_mut().zip(msg.as_bytes()[..end].iter()) {
        *d = *b as c_char;
    }
    dst[end] = 0;
}

fn panic_message(p: Box<dyn std::any::Any + Send>) -> String {
    let what = p
        .downcast_ref::<&str>()
        .map(|s| s.to_string())
        .or_else(|| p.downcast_ref::<String>().cloned())
        .unwrap_or_else(|| "unknown panic".into());
    format!("internal error in the Rust importer (caught, nothing was corrupted): {what}")
}

/// Returns 1 when the Rust importer handles this file's format.
///
/// # Safety
/// `path` must be null or a NUL-terminated string valid for the call.
#[no_mangle]
pub unsafe extern "C" fn ooc_rs_handles(path: *const c_char) -> i32 {
    catch_unwind(|| c_path(path).ok().and_then(|p| kind_of(&p)).is_some() as i32).unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn ooc_rs_version() -> *const c_char {
    concat!("ooc_import ", env!("CARGO_PKG_VERSION"), "\0").as_ptr() as *const c_char
}

/// Header/metadata probe for the import dialog. Returns 1 on success.
///
/// # Safety
/// `path` must be a NUL-terminated string; `out` null or a writable
/// OocRsProbe; `err` null or a writable buffer of `err_len` bytes.
#[no_mangle]
pub unsafe extern "C" fn ooc_rs_probe(
    path: *const c_char,
    store_source_index: i32,
    out: *mut OocRsProbe,
    err: *mut c_char,
    err_len: usize,
) -> i32 {
    let res = catch_unwind(|| -> Result<OocRsProbe, String> {
        let p = c_path(path)?;
        let ctx = Ctx::default().with_log(Box::new(|_, _| {}));
        let src = probe(&p, store_source_index != 0, &ctx)?;
        let bb = peek_bbox(&p);
        Ok(OocRsProbe {
            format: src.format as u32,
            schema: src.schema as u32,
            attr_stride: src.attr_stride,
            canon_field_mask: src.canon_field_mask,
            las_record_len: src.las_record_len,
            las_point_format: src.las_point_format,
            estimated_points: bb.estimated_points,
            bbox_min: bb.bmin,
            bbox_max: bb.bmax,
            bbox_valid: bb.valid as i32,
            has_crs: (!src.crs_wkt.is_empty()) as i32,
            origin: src.origin,
        })
    })
    .unwrap_or_else(|p| Err(panic_message(p)));

    match res {
        Ok(info) => {
            if !out.is_null() {
                // SAFETY: the caller passes a valid, writable OocRsProbe.
                unsafe { out.write(info) };
            }
            1
        }
        Err(msg) => {
            if !err.is_null() && err_len > 0 {
                // SAFETY: the caller passes a writable buffer of err_len bytes.
                let buf = unsafe { std::slice::from_raw_parts_mut(err, err_len) };
                write_c_string(buf, &msg);
            }
            0
        }
    }
}

fn build_params(p: &OocRsImportParams) -> BuildParams {
    BuildParams { internal_max: p.internal_max, leaf_max: p.leaf_max, max_level: p.max_level }
}

fn mode_of(m: i32) -> Mode {
    match m {
        1 => Mode::InMemory,
        2 => Mode::Streaming,
        _ => Mode::Auto,
    }
}

/// The import context for a call: the caller's callbacks and resources.
fn make_ctx(params: &OocRsImportParams) -> Ctx {
    let user = UserPtr(params.user);
    let progress = params.progress;
    let log = params.log;
    let phase = params.phase;
    let mut ctx = Ctx::default()
        .with_log(Box::new(move |lvl, msg| {
            let u = user;
            match log {
                Some(f) => {
                    let c = CString::new(msg.replace('\0', " ")).unwrap_or_default();
                    f(u.0, if lvl == LogLevel::Warning { 1 } else { 0 }, c.as_ptr());
                }
                None => eprintln!("{msg}"),
            }
        }))
        .with_progress(Box::new(move |done, total| {
            let u = user;
            progress.map(|f| f(u.0, done, total) != 0).unwrap_or(true)
        }))
        .with_phase(Box::new(move |name| {
            let u = user;
            if let Some(f) = phase {
                let c = CString::new(name).unwrap_or_default();
                f(u.0, c.as_ptr());
            }
        }));
    if params.threads > 0 {
        ctx.threads = params.threads as usize;
    }
    if params.file_limit > 0 {
        ctx.file_limit = params.file_limit as usize;
    }
    ctx.available_memory = params.available_memory;
    ctx.reclaimable_memory = params.reclaimable_memory;
    ctx
}

fn reset_result(result: &mut OocRsImportResult) {
    result.points = 0;
    result.nodes = 0;
    result.file_bytes = 0;
    result.streaming = 0;
    result.error[0] = 0;
}

fn finish_result(outcome: Result<ImportSummary, String>, result: &mut OocRsImportResult) -> i32 {
    match outcome {
        Ok(s) => {
            result.points = s.points;
            result.nodes = s.nodes;
            result.file_bytes = s.file_bytes;
            result.streaming = s.streaming as i32;
            1
        }
        Err(msg) => {
            write_c_string(&mut result.error, &msg);
            0
        }
    }
}

/// Imports `src_path` into `dst_path`. Returns 1 on success; on failure the
/// result's `error` holds a message.
///
/// # Safety
/// `p` must point to a valid OocRsImportParams whose strings are
/// NUL-terminated and whose callbacks are thread-safe; `out` must point to a
/// writable OocRsImportResult. Both must stay valid until the call returns.
#[no_mangle]
pub unsafe extern "C" fn ooc_rs_import(p: *const OocRsImportParams, out: *mut OocRsImportResult) -> i32 {
    if p.is_null() || out.is_null() {
        return 0;
    }
    // SAFETY: both pointers come from the caller and are valid for this call.
    let (params, result) = unsafe { (&*p, &mut *out) };
    reset_result(result);

    let outcome = catch_unwind(AssertUnwindSafe(|| {
        let req = ImportRequest {
            src: c_path(params.src_path)?,
            dst: c_path(params.dst_path)?,
            params: build_params(params),
            store_source_index: params.store_source_index != 0,
            mode: mode_of(params.mode),
        };
        run_import(&req, &make_ctx(params))
    }))
    .unwrap_or_else(|p| Err(panic_message(p)));
    finish_result(outcome, result)
}

/// Merges `src_count` sources into one multi-source .ooc at
/// `base.dst_path` (`base.src_path` is ignored). Returns 1 on success; on
/// failure the result's `error` holds a message.
///
/// # Safety
/// As ooc_rs_import; additionally `src_paths` must point to `src_count`
/// NUL-terminated strings valid for the call.
#[no_mangle]
pub unsafe extern "C" fn ooc_rs_merge(
    src_paths: *const *const c_char,
    src_count: i32,
    base: *const OocRsImportParams,
    out: *mut OocRsImportResult,
) -> i32 {
    if base.is_null() || out.is_null() {
        return 0;
    }
    // SAFETY: both pointers come from the caller and are valid for this call.
    let (params, result) = unsafe { (&*base, &mut *out) };
    reset_result(result);

    let outcome = catch_unwind(AssertUnwindSafe(|| {
        if src_paths.is_null() || src_count <= 0 {
            return Err("No source files to merge".to_string());
        }
        // SAFETY: the caller passes an array of src_count string pointers.
        let ptrs = unsafe { std::slice::from_raw_parts(src_paths, src_count as usize) };
        let mut srcs = Vec::with_capacity(ptrs.len());
        for &p in ptrs {
            srcs.push(c_path(p)?);
        }
        let req = MergeRequest {
            srcs,
            dst: c_path(params.dst_path)?,
            params: build_params(params),
            store_source_index: params.store_source_index != 0,
            mode: mode_of(params.mode),
        };
        run_merge(&req, &make_ctx(params))
    }))
    .unwrap_or_else(|p| Err(panic_message(p)));
    finish_result(outcome, result)
}

#[repr(C)]
pub struct OocRsAppendResult {
    pub points_added: u64,
    pub points_total: u64,
    pub nodes_total: u64,
    pub nodes_rewritten: u64,
    pub nodes_added: u64,
    pub file_bytes: u64,
    pub dead_bytes: u64,
    pub obsolete_bytes: u64,
    pub sources_total: u32,
    pub mask_carried: i32,
    pub error: [c_char; 1024],
}

/// Adds `src_count` already-registered LAS / E57 / OOC1 files to the
/// existing .ooc at `target`. The result replaces `target` atomically, or —
/// when `base.dst_path` is non-null and non-empty — is written there and
/// `target` is left as it is. Of `base` only the threads, memory figures and
/// callbacks are used (the tree keeps the target's build parameters).
/// Returns 1 on success; on failure `out.error` holds a message and nothing
/// was changed.
///
/// # Safety
/// `target` and the `src_count` strings of `src_paths` must be NUL-terminated
/// and valid for the call; `base` must point to a valid OocRsImportParams
/// (whose src_path is ignored) with thread-safe callbacks; `out` must point
/// to a writable OocRsAppendResult; `transform16` is null or points to 16
/// doubles (row-major 4×4 rigid transformation applied to the added data).
#[no_mangle]
pub unsafe extern "C" fn ooc_rs_append(
    target: *const c_char,
    src_paths: *const *const c_char,
    src_count: i32,
    base: *const OocRsImportParams,
    transform16: *const f64,
    out: *mut OocRsAppendResult,
) -> i32 {
    if base.is_null() || out.is_null() {
        return 0;
    }
    // SAFETY: both pointers come from the caller and are valid for this call.
    let (params, result) = unsafe { (&*base, &mut *out) };
    result.points_added = 0;
    result.points_total = 0;
    result.nodes_total = 0;
    result.nodes_rewritten = 0;
    result.nodes_added = 0;
    result.file_bytes = 0;
    result.dead_bytes = 0;
    result.obsolete_bytes = 0;
    result.sources_total = 0;
    result.mask_carried = 0;
    result.error[0] = 0;

    let outcome = catch_unwind(AssertUnwindSafe(|| {
        if src_paths.is_null() || src_count <= 0 {
            return Err("No files to add".to_string());
        }
        // SAFETY: the caller passes an array of src_count string pointers.
        let ptrs = unsafe { std::slice::from_raw_parts(src_paths, src_count as usize) };
        let mut srcs = Vec::with_capacity(ptrs.len());
        for &p in ptrs {
            srcs.push(c_path(p)?);
        }
        let output = if params.dst_path.is_null() {
            None
        } else {
            Some(c_path(params.dst_path)?).filter(|p| !p.as_os_str().is_empty())
        };
        let transform = if transform16.is_null() {
            None
        } else {
            // SAFETY: the caller passes 16 doubles when the pointer is non-null.
            let v = unsafe { std::slice::from_raw_parts(transform16, 16) };
            let mut m = [0.0; 16];
            m.copy_from_slice(v);
            Some(m)
        };
        let req = AppendRequest { target: c_path(target)?, srcs, output, transform };
        run_append(&req, &make_ctx(params))
    }))
    .unwrap_or_else(|p| Err(panic_message(p)));

    match outcome {
        Ok(s) => {
            result.points_added = s.points_added;
            result.points_total = s.points_total;
            result.nodes_total = s.nodes_total;
            result.nodes_rewritten = s.nodes_rewritten;
            result.nodes_added = s.nodes_added;
            result.file_bytes = s.file_bytes;
            result.dead_bytes = s.dead_bytes;
            result.obsolete_bytes = s.obsolete_removed;
            result.sources_total = s.sources_total;
            result.mask_carried = s.mask_carried as i32;
            1
        }
        Err(msg) => {
            write_c_string(&mut result.error, &msg);
            0
        }
    }
}

#[repr(C)]
pub struct OocRsCompactResult {
    pub bytes_before: u64,
    pub bytes_after: u64,
    pub moved_bytes: u64,
    pub unused_before: u64,
    pub unused_after: u64,
    pub version: u32,
    pub error: [c_char; 1024],
}

/// Removes the obsolete data of the OOC1 file at `path` (what updates leave
/// behind), or — with `dry_run` non-zero — only says what that would give,
/// changing nothing. Node indices and point order are kept, so every sidecar
/// stays valid. The compaction replaces `path` atomically. `base` is null or
/// supplies the callbacks (the rest of it is ignored). Returns 1 on success;
/// on failure `out.error` holds a message and nothing was changed.
///
/// # Safety
/// `path` must be a NUL-terminated string valid for the call; `base` must be
/// null or point to a valid OocRsImportParams with thread-safe callbacks;
/// `out` must point to a writable OocRsCompactResult.
#[no_mangle]
pub unsafe extern "C" fn ooc_rs_compact(
    path: *const c_char,
    dry_run: i32,
    base: *const OocRsImportParams,
    out: *mut OocRsCompactResult,
) -> i32 {
    if out.is_null() {
        return 0;
    }
    // SAFETY: the pointers come from the caller and are valid for this call.
    let (params, result) = unsafe { (base.as_ref(), &mut *out) };
    result.bytes_before = 0;
    result.bytes_after = 0;
    result.moved_bytes = 0;
    result.unused_before = 0;
    result.unused_after = 0;
    result.version = 0;
    result.error[0] = 0;

    let outcome = catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: the caller passes a NUL-terminated string.
        let p = unsafe { c_path(path) }?;
        if dry_run != 0 {
            crate::compact::analyze_compact(&p)
        } else {
            let ctx = params.map(make_ctx).unwrap_or_default();
            crate::compact::run_compact(&p, &ctx)
        }
    }))
    .unwrap_or_else(|p| Err(panic_message(p)));

    match outcome {
        Ok(s) => {
            result.bytes_before = s.bytes_before;
            result.bytes_after = s.bytes_after;
            result.moved_bytes = s.moved;
            result.unused_before = s.unused_before;
            result.unused_after = s.gap_bytes;
            result.version = s.version;
            1
        }
        Err(msg) => {
            write_c_string(&mut result.error, &msg);
            0
        }
    }
}
