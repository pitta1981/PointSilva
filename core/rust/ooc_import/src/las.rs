//! Native LAS reader (formats 0–10, LAS 1.0–1.4).
//!
//! Every value taken from the file is checked before it is used as a size or
//! an offset: a record length too short to hold X/Y/Z, a point block that
//! starts past the end of the file or a truncated point section are reported
//! as errors (or, for truncation, read as far as the data goes) instead of
//! being trusted.

use crate::color::{elev_color, scale8};
use crate::ctx::{json_blob, Ctx, Result};
use crate::format::*;
use crate::io::*;
use crate::meta::{attr_schema_json, source_manifest};
use rayon::prelude::*;
use std::fs::File;
use std::path::Path;

/// The LAS public header, fields at their LAS 1.4 offsets. The first 375
/// bytes of the file are parsed whatever `header_size` says, zero-filled when
/// the file is shorter — exactly what the C++ reader does — and the 1.4-only
/// fields are only consulted when the version says they are meaningful.
#[derive(Clone, Debug, Default)]
pub struct LasHeader {
    pub v_major: u8,
    pub v_minor: u8,
    pub header_size: u16,
    pub offset_to_points: u32,
    pub num_vlrs: u32,
    pub point_format_id: u8,
    pub point_record_len: u16,
    pub legacy_pt_count: u32,
    pub scale: [f64; 3],
    pub offset: [f64; 3],
    pub max: [f64; 3],
    pub min: [f64; 3],
    pub evlr_offset: u64,
    pub num_evlrs: u32,
    pub pt_count14: u64,
}

pub const LAS_HEADER_PARSE_BYTES: usize = 375;

impl LasHeader {
    pub fn parse(raw: &[u8]) -> Option<LasHeader> {
        let mut b = [0u8; LAS_HEADER_PARSE_BYTES];
        let n = raw.len().min(LAS_HEADER_PARSE_BYTES);
        b[..n].copy_from_slice(&raw[..n]);
        if &b[0..4] != b"LASF" {
            return None;
        }
        Some(LasHeader {
            v_major: b[24],
            v_minor: b[25],
            header_size: le_u16(&b, 94),
            offset_to_points: le_u32(&b, 96),
            num_vlrs: le_u32(&b, 100),
            point_format_id: b[104],
            point_record_len: le_u16(&b, 105),
            legacy_pt_count: le_u32(&b, 107),
            scale: [le_f64(&b, 131), le_f64(&b, 139), le_f64(&b, 147)],
            offset: [le_f64(&b, 155), le_f64(&b, 163), le_f64(&b, 171)],
            max: [le_f64(&b, 179), le_f64(&b, 195), le_f64(&b, 211)],
            min: [le_f64(&b, 187), le_f64(&b, 203), le_f64(&b, 219)],
            evlr_offset: le_u64(&b, 235),
            num_evlrs: le_u32(&b, 243),
            pt_count14: le_u64(&b, 247),
        })
    }

    pub fn is_14(&self) -> bool {
        self.v_major == 1 && self.v_minor >= 4
    }

    /// Point count, preferring the 1.4 64-bit field when populated.
    pub fn point_count(&self) -> u64 {
        if self.is_14() && self.pt_count14 > 0 {
            self.pt_count14
        } else {
            self.legacy_pt_count as u64
        }
    }

    /// Local origin: the bbox centre (lasOrigin). Every LAS code path uses it.
    pub fn origin(&self) -> [f64; 3] {
        [
            (self.min[0] + self.max[0]) * 0.5,
            (self.min[1] + self.max[1]) * 0.5,
            (self.min[2] + self.max[2]) * 0.5,
        ]
    }

    pub fn format(&self) -> u8 {
        self.point_format_id & 0x3F
    }
}

pub fn read_header(path: &Path) -> Result<LasHeader> {
    let mut f = File::open(path).map_err(|e| format!("Cannot open {}: {e}", path.display()))?;
    let mut raw = [0u8; LAS_HEADER_PARSE_BYTES];
    let n = read_up_to(&mut f, &mut raw).map_err(|e| format!("Cannot read {}: {e}", path.display()))?;
    LasHeader::parse(&raw[..n]).ok_or_else(|| format!("Not a LAS file (bad signature): {}", path.display()))
}

/// Byte offset of the first colour channel in a LAS record; None without colour.
pub fn rgb_offset_for_format(fmt: u8) -> Option<usize> {
    match fmt {
        2 => Some(20),
        3 | 5 => Some(28),
        7 | 8 | 10 => Some(30),
        _ => None,
    }
}

/// The one place a LAS record becomes a Point3f (LasPointDecoder).
#[derive(Clone, Debug)]
pub struct LasPointDecoder {
    scale: [f64; 3],
    offset: [f64; 3],
    origin: [f64; 3],
    rgb_off: Option<usize>,
    zmin: f32,
    zrange: f32,
    pub record_len: usize,
}

impl LasPointDecoder {
    pub fn new(h: &LasHeader) -> Result<Self> {
        Self::with_origin(h, h.origin())
    }

    /// As new(), subtracting `origin` instead of the file's own bbox centre
    /// (a merge puts every source in one common local frame).
    pub fn with_origin(h: &LasHeader, origin: [f64; 3]) -> Result<Self> {
        let record_len = h.point_record_len as usize;
        if record_len < 12 {
            return Err(format!(
                "Invalid LAS point record length {record_len} (must hold at least X, Y, Z)"
            ));
        }
        let rgb_off = rgb_offset_for_format(h.format()).filter(|&o| o + 5 < record_len);
        Ok(LasPointDecoder {
            scale: h.scale,
            offset: h.offset,
            origin,
            rgb_off,
            zmin: (h.min[2] - origin[2]) as f32,
            zrange: (h.max[2] - h.min[2]) as f32,
            record_len,
        })
    }

    pub fn has_rgb(&self) -> bool {
        self.rgb_off.is_some()
    }

    #[inline]
    pub fn decode(&self, p: &[u8]) -> Point3f {
        let raw = [le_i32(p, 0), le_i32(p, 4), le_i32(p, 8)];
        let x = (raw[0] as f64 * self.scale[0] + self.offset[0] - self.origin[0]) as f32;
        let y = (raw[1] as f64 * self.scale[1] + self.offset[1] - self.origin[1]) as f32;
        let z = (raw[2] as f64 * self.scale[2] + self.offset[2] - self.origin[2]) as f32;
        let (r, g, b) = match self.rgb_off {
            Some(o) => (scale8(le_u16(p, o)), scale8(le_u16(p, o + 2)), scale8(le_u16(p, o + 4))),
            None => {
                let t = if self.zrange > 0.0 { (z - self.zmin) / self.zrange } else { 0.5 };
                elev_color(t)
            }
        };
        Point3f { x, y, z, r, g, b, pad: 0 }
    }
}

// ── peekBbox ─────────────────────────────────────────────────────────────────
pub fn peek_bbox(path: &Path) -> BboxInfo {
    let mut info = BboxInfo::default();
    let Ok(h) = read_header(path) else { return info };
    let o = h.origin();
    for k in 0..3 {
        // float arithmetic, as the C++ code: (float)min − (float)origin
        info.bmin[k] = h.min[k] as f32 - o[k] as f32;
        info.bmax[k] = h.max[k] as f32 - o[k] as f32;
    }
    info.estimated_points = h.point_count() as i64;
    info.valid = info.estimated_points > 0;
    info
}

// ── probe ────────────────────────────────────────────────────────────────────

/// Finds the OGC WKT record (LASF_Projection / 2112) in a VLR or EVLR region.
pub fn find_wkt_in_vlrs(region: &[u8], extended: bool) -> Option<String> {
    let hdr_len = if extended { 60 } else { 54 };
    let mut pos = 0usize;
    while pos + hdr_len <= region.len() {
        let p = &region[pos..];
        let user = &p[2..18];
        let user_len = user.iter().position(|&c| c == 0).unwrap_or(user.len());
        let record_id = le_u16(p, 18);
        let payload_len = if extended { le_u64(p, 20) } else { le_u16(p, 20) as u64 };
        let at = pos + hdr_len;
        if payload_len > (region.len() - at) as u64 {
            break; // truncated
        }
        let len = payload_len as usize;
        if &user[..user_len] == b"LASF_Projection" && record_id == 2112 {
            let mut wkt = region[at..at + len].to_vec();
            while wkt.last() == Some(&0) {
                wkt.pop();
            }
            return Some(String::from_utf8_lossy(&wkt).into_owned());
        }
        pos = at + len;
    }
    None
}

pub fn probe(path: &Path, store_source_index: bool, ctx: &Ctx) -> Result<SourceInfo> {
    let h = read_header(path)?;
    let mut src = SourceInfo {
        format: SourceFormat::Las,
        schema: AttrSchema::RawLas,
        las_point_format: h.format() as u32,
        las_record_len: h.point_record_len as u32,
        attr_stride: h.point_record_len as u32,
        store_source_index,
        origin: h.origin(),
        ..Default::default()
    };

    let mut f = File::open(path).map_err(|e| format!("Cannot open {}: {e}", path.display()))?;
    let file_size = f.metadata().map(|m| m.len()).unwrap_or(0);
    let io_err = |e: std::io::Error| format!("Cannot read {}: {e}", path.display());

    // Public header, verbatim: exactly header_size bytes.
    let header = read_range(&mut f, 0, h.header_size as u64).map_err(io_err)?;
    src.blobs.push(OocBlob { tag: tag::LasHeader, flags: 0, data: header });

    // VLR region, verbatim.
    let mut vlr_region = Vec::new();
    if h.offset_to_points as u64 > h.header_size as u64 {
        vlr_region = read_range(
            &mut f,
            h.header_size as u64,
            h.offset_to_points as u64 - h.header_size as u64,
        )
        .map_err(io_err)?;
        src.blobs.push(OocBlob { tag: tag::LasVlrs, flags: 0, data: vlr_region.clone() });
    }

    // EVLR region, verbatim (LAS 1.4).
    let mut evlr_region = Vec::new();
    if h.is_14() && h.num_evlrs > 0 && h.evlr_offset > 0 && h.evlr_offset < file_size {
        evlr_region = read_range(&mut f, h.evlr_offset, file_size - h.evlr_offset).map_err(io_err)?;
        src.blobs.push(OocBlob { tag: tag::LasEvlrs, flags: 0, data: evlr_region.clone() });
    }

    src.crs_wkt = find_wkt_in_vlrs(&vlr_region, false)
        .or_else(|| find_wkt_in_vlrs(&evlr_region, true))
        .unwrap_or_default();

    src.blobs.push(OocBlob {
        tag: tag::Manifest,
        flags: 0,
        data: json_blob(&source_manifest(path, "LAS", h.point_count() as i64)),
    });
    src.blobs.push(OocBlob { tag: tag::AttrSchema, flags: 0, data: json_blob(&attr_schema_json(&src)) });

    ctx.info(&format!(
        "probeLas: {} fmt {} recLen {} VLRs {} B, EVLRs {} B, {}",
        path.display(),
        src.las_point_format,
        src.las_record_len,
        vlr_region.len(),
        evlr_region.len(),
        if src.crs_wkt.is_empty() { "no WKT" } else { "WKT present" }
    ));
    Ok(src)
}

// ── read ─────────────────────────────────────────────────────────────────────

const CHUNK_RECORDS: usize = 1 << 20;

/// Streams every point of the file through `cb` in batches of up to 1 M
/// points. The next chunk is read on a background thread while this one is
/// decoded in parallel.
pub fn read(
    path: &Path,
    src: &SourceInfo,
    ctx: &Ctx,
    cb: &mut dyn FnMut(PointSet, i64) -> Result<()>,
) -> Result<()> {
    let h = read_header(path)?;
    let n_pts = h.point_count();
    if n_pts == 0 {
        return Err("LAS file has 0 points".into());
    }
    let dec = LasPointDecoder::with_origin(&h, src.read_origin.unwrap_or_else(|| h.origin()))?;
    let rec_len = dec.record_len;
    let stride = src.attr_record_stride() as usize;
    let want_attr = src.schema == AttrSchema::RawLas && stride > 0;
    if want_attr && src.attr_stride as usize != rec_len {
        return Err(format!(
            "LAS record length changed since probe ({} vs {})",
            rec_len, src.attr_stride
        ));
    }
    if want_attr && stride != rec_len + if src.store_source_index { 8 } else { 0 } {
        return Err("Attribute stride does not match the LAS record layout".into());
    }

    ctx.info(&format!(
        "LAS {}.{}  format {}  points {} {}{}",
        h.v_major,
        h.v_minor,
        h.format(),
        n_pts,
        if dec.has_rgb() { " with RGB" } else { " no RGB (elevation colour)" },
        if want_attr { " + raw records" } else { "" }
    ));

    let file = File::open(path).map_err(|e| format!("Cannot open: {} ({e})", path.display()))?;
    let mut ra = ReadAhead::new(file, h.offset_to_points as u64, n_pts, rec_len, CHUNK_RECORDS)
        .map_err(|e| format!("Cannot read {}: {e}", path.display()))?;

    let mut total_read: u64 = 0;
    while let Some(chunk) = ra.next_chunk() {
        let buf = chunk.map_err(|e| format!("I/O error reading {}: {e}", path.display()))?;
        let got = buf.len() / rec_len;
        let mut batch = PointSet::with_stride(stride as u32);
        batch.xyz = vec![Point3f::default(); got];
        batch
            .xyz
            .par_iter_mut()
            .zip(buf.par_chunks_exact(rec_len))
            .for_each(|(o, r)| *o = dec.decode(r));
        if want_attr {
            batch.attr = vec![0u8; got * stride];
            let base = total_read;
            let with_index = src.store_source_index;
            batch
                .attr
                .par_chunks_exact_mut(stride)
                .zip(buf.par_chunks_exact(rec_len))
                .enumerate()
                .for_each(|(i, (a, r))| {
                    a[..rec_len].copy_from_slice(r);
                    if with_index {
                        a[rec_len..rec_len + 8].copy_from_slice(&(base + i as u64).to_le_bytes());
                    }
                });
        }
        ra.give_back(buf);
        total_read += got as u64;
        cb(batch, n_pts as i64)?;
    }

    if total_read < n_pts {
        ctx.warn(&format!(
            "LAS: file is truncated — read {} of the {} points its header declares",
            total_read, n_pts
        ));
    }
    ctx.info(&format!("LAS: read {total_read} / {n_pts} points"));
    if total_read == 0 {
        return Err("LAS file contains no readable points".into());
    }
    Ok(())
}

/// A cheap second read of the point positions for the streaming planner
/// (CloudReader::prescan). Returns false if the whole file could not be read.
pub fn prescan(path: &Path, cb: &mut dyn FnMut(&[Point3f])) -> Result<bool> {
    prescan_with_origin(path, None, cb)
}

/// prescan() in the frame of `origin` (None = the file's own).
pub fn prescan_with_origin(path: &Path, origin: Option<[f64; 3]>, cb: &mut dyn FnMut(&[Point3f])) -> Result<bool> {
    let h = read_header(path)?;
    let n_pts = h.point_count();
    let dec = LasPointDecoder::with_origin(&h, origin.unwrap_or_else(|| h.origin()))?;
    let rec_len = dec.record_len;
    let file = File::open(path).map_err(|e| format!("Cannot open: {} ({e})", path.display()))?;
    let mut ra = ReadAhead::new(file, h.offset_to_points as u64, n_pts, rec_len, CHUNK_RECORDS)
        .map_err(|e| format!("Cannot read {}: {e}", path.display()))?;
    let mut pts: Vec<Point3f> = Vec::new();
    let mut done: u64 = 0;
    while let Some(chunk) = ra.next_chunk() {
        let buf = chunk.map_err(|e| format!("I/O error reading {}: {e}", path.display()))?;
        let got = buf.len() / rec_len;
        pts.resize(got, Point3f::default());
        pts.par_iter_mut()
            .zip(buf.par_chunks_exact(rec_len))
            .for_each(|(o, r)| *o = dec.decode(r));
        ra.give_back(buf);
        cb(&pts);
        done += got as u64;
    }
    Ok(done == n_pts)
}

/// Rebuilds points from stored attribute records (CloudReader::pointDecoder),
/// for the streaming build's compact spill layout. None unless the records
/// are raw LAS records of the file's own length.
pub fn point_decoder(path: &Path, src: &SourceInfo) -> Option<LasPointDecoder> {
    if src.schema != AttrSchema::RawLas || src.format != SourceFormat::Las {
        return None;
    }
    let h = read_header(path).ok()?;
    if h.point_record_len as u32 != src.las_record_len {
        return None;
    }
    LasPointDecoder::new(&h).ok()
}
