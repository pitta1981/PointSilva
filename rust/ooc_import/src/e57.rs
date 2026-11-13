//! E57 reader: metadata from the XML section (e57meta), point records and
//! image blobs through the pure-Rust `e57` crate.

use crate::color::{elev_color, scale8};
use crate::ctx::{json_blob, Ctx, Result};
use crate::e57meta::*;
use crate::format::*;
use crate::meta::{attr_schema_json, source_manifest};
use e57::{Blob, E57Reader, RecordDataType, RecordName, RecordValue};
use roxmltree::Document;
use serde_json::{json, Value};
use std::path::Path;

/// The file's metadata, parsed once.
pub struct E57Meta {
    pub xml: Vec<u8>,
    pub root: Root,
    pub scans: Vec<Data3D>,
    pub images: Vec<Image2D>,
    pub nor_prefix_uri: Option<String>,
}

pub fn read_meta(path: &Path) -> Result<E57Meta> {
    let xml = xml_section(path)?;
    let text = std::str::from_utf8(&xml).map_err(|_| "E57 XML section is not UTF-8".to_string())?;
    let doc = Document::parse(text).map_err(|e| format!("Cannot parse the E57 XML section: {e}"))?;
    let root_node = doc.root_element();
    let nor_uri = extension_uri(&root_node, "nor");
    let nor_ext = has_extension_prefix(&root_node, "nor");
    let root_x = X(root_node);
    let root = read_root(root_x);

    let mut scans = Vec::new();
    if let Some(d3) = root_x.get("data3D") {
        for child in d3.children() {
            if child.ty() == "Structure" {
                scans.push(read_data3d(child, nor_ext)?);
            }
        }
    }
    let mut images = Vec::new();
    if let Some(i2) = root_x.get("images2D") {
        for child in i2.children() {
            if child.ty() == "Structure" {
                images.push(read_image2d(child));
            }
        }
    }
    drop(doc);
    Ok(E57Meta { xml, root, scans, images, nor_prefix_uri: nor_uri })
}

/// Union of the fields present across all scans (e57UnionFieldMask).
fn union_field_mask(scans: &[Data3D]) -> u32 {
    let mut mask = 0;
    for d in scans {
        let pf = &d.point_fields;
        if pf.cartesian_x || pf.cartesian_y || pf.cartesian_z {
            mask |= E57F_CARTESIAN;
        }
        if pf.spherical_range || pf.spherical_azimuth || pf.spherical_elevation {
            mask |= E57F_SPHERICAL;
        }
        if pf.time_stamp {
            mask |= E57F_TIMESTAMP;
        }
        if pf.intensity {
            mask |= E57F_INTENSITY;
        }
        if pf.normal_x || pf.normal_y || pf.normal_z {
            mask |= E57F_NORMALS;
        }
        if pf.row_index || pf.column_index {
            mask |= E57F_ROWCOL;
        }
        if pf.color_red || pf.color_green || pf.color_blue {
            mask |= E57F_COLOR_RGB16;
        }
        if pf.return_index || pf.return_count {
            mask |= E57F_RETURNS;
        }
        if pf.cartesian_invalid_state
            || pf.spherical_invalid_state
            || pf.is_intensity_invalid
            || pf.is_color_invalid
            || pf.is_time_stamp_invalid
        {
            mask |= E57F_INVALID_FLAGS;
        }
    }
    if scans.len() > 1 {
        mask |= E57F_SCAN_INDEX;
    }
    mask
}

/// v' = v + 2w(q×v) + 2 q×(q×v), then + t.
#[inline]
fn rotate(q: &[f64; 4], l: [f64; 3]) -> [f64; 3] {
    let (qw, qx, qy, qz) = (q[0], q[1], q[2], q[3]);
    let (lx, ly, lz) = (l[0], l[1], l[2]);
    let c0 = qy * lz - qz * ly;
    let c1 = qz * lx - qx * lz;
    let c2 = qx * ly - qy * lx;
    [
        lx + 2.0 * (qw * c0 + qy * c2 - qz * c1),
        ly + 2.0 * (qw * c1 + qz * c0 - qx * c2),
        lz + 2.0 * (qw * c2 + qx * c1 - qy * c0),
    ]
}

pub fn peek_bbox(path: &Path) -> BboxInfo {
    let mut info = BboxInfo::default();
    let Ok(meta) = read_meta(path) else { return info };
    if meta.scans.is_empty() {
        return info;
    }
    let o = meta.scans[0].pose.tr;
    let mut first = true;
    for d in &meta.scans {
        info.estimated_points += d.point_count;
        let t = [d.pose.tr[0] - o[0], d.pose.tr[1] - o[1], d.pose.tr[2] - o[2]];
        let cb = &d.cartesian_bounds;
        for ci in 0..8 {
            let l = [cb[ci & 1], cb[2 + ((ci >> 1) & 1)], cb[4 + ((ci >> 2) & 1)]];
            let r = rotate(&d.pose.rot, l);
            let w = [(r[0] + t[0]) as f32, (r[1] + t[1]) as f32, (r[2] + t[2]) as f32];
            if first {
                info.bmin = w;
                info.bmax = w;
                first = false;
            } else {
                for k in 0..3 {
                    info.bmin[k] = if w[k] < info.bmin[k] { w[k] } else { info.bmin[k] };
                    info.bmax[k] = if info.bmax[k] < w[k] { w[k] } else { info.bmax[k] };
                }
            }
        }
    }
    info.valid = !first;
    info
}

pub fn probe(path: &Path, store_source_index: bool, ctx: &Ctx) -> Result<SourceInfo> {
    let meta = read_meta(path)?;
    if meta.scans.is_empty() {
        return Err("E57 file has no scans".into());
    }
    let mut src = SourceInfo {
        format: SourceFormat::E57,
        schema: AttrSchema::CanonicalE57,
        canon_field_mask: union_field_mask(&meta.scans),
        store_source_index,
        origin: meta.scans[0].pose.tr,
        crs_wkt: meta.root.coordinate_metadata.clone(),
        ..Default::default()
    };
    src.attr_stride = e57_record_size(src.canon_field_mask);

    let total_pts: i64 = meta.scans.iter().map(|d| d.point_count).sum();
    let scans: Vec<Value> = meta.scans.iter().map(data3d_json).collect();
    let root = json!({
        "formatName": meta.root.format_name,
        "guid": meta.root.guid,
        "versionMajor": meta.root.version_major,
        "versionMinor": meta.root.version_minor,
        "e57LibraryVersion": meta.root.library_version,
        "coordinateMetadata": meta.root.coordinate_metadata,
        "scans": scans,
    });
    src.blobs.push(OocBlob { tag: tag::E57Scans, flags: 0, data: json_blob(&root) });
    src.blobs.push(OocBlob { tag: tag::E57Xml, flags: 0, data: meta.xml.clone() });

    // Images: one blob per photograph, tagged with its index.
    let img_count = meta.images.len();
    if img_count > 0 {
        let mut reader = E57Reader::from_file(path).map_err(|e| format!("E57 error: {e}"))?;
        let mut images = Vec::new();
        for (i, img) in meta.images.iter().enumerate() {
            let mut m = img.json.clone();
            if let Some((proj, ty, off, len)) = img.data {
                let mut data: Vec<u8> = Vec::with_capacity(len as usize);
                match reader.blob(&Blob::new(off, len), &mut data) {
                    Ok(got) if got == len => {
                        src.blobs.push(OocBlob { tag: tag::E57ImgData, flags: i as u32, data });
                        if let Value::Object(o) = &mut m {
                            o.insert("blobIndex".into(), json!(i as i64));
                            o.insert("projection".into(), json!(proj));
                            o.insert("imageType".into(), json!(ty));
                            o.insert("imageBytes".into(), json!(len.to_string()));
                        }
                    }
                    Ok(_) | Err(_) => ctx.warn(&format!("probeE57: could not read the data of image {i}")),
                }
            }
            images.push(m);
        }
        if !images.is_empty() {
            src.blobs.push(OocBlob { tag: tag::E57Images, flags: 0, data: json_blob(&json!({ "images": images })) });
        }
    }

    src.blobs.push(OocBlob {
        tag: tag::Manifest,
        flags: 0,
        data: json_blob(&source_manifest(path, "E57", total_pts)),
    });
    src.blobs.push(OocBlob { tag: tag::AttrSchema, flags: 0, data: json_blob(&attr_schema_json(&src)) });

    ctx.info(&format!(
        "probeE57: {} {} scan(s), {} image(s), stride {} B/pt",
        path.display(),
        meta.scans.len(),
        img_count,
        src.attr_record_stride()
    ));
    Ok(src)
}

// ── Point reading ────────────────────────────────────────────────────────────

#[derive(Clone, Copy, PartialEq, Eq)]
enum Field {
    CartX,
    CartY,
    CartZ,
    CartInvalid,
    SphR,
    SphA,
    SphE,
    SphInvalid,
    Intensity,
    IntInvalid,
    Red,
    Green,
    Blue,
    ColInvalid,
    Row,
    Col,
    RetIdx,
    RetCnt,
    Time,
    TimeInvalid,
    NormX,
    NormY,
    NormZ,
    Other,
}

fn field_of(name: &RecordName, pf: &PointFields, nor_uri: Option<&str>) -> Field {
    match name {
        RecordName::CartesianX => Field::CartX,
        RecordName::CartesianY => Field::CartY,
        RecordName::CartesianZ => Field::CartZ,
        RecordName::CartesianInvalidState => Field::CartInvalid,
        RecordName::SphericalRange => Field::SphR,
        RecordName::SphericalAzimuth => Field::SphA,
        RecordName::SphericalElevation => Field::SphE,
        RecordName::SphericalInvalidState => Field::SphInvalid,
        RecordName::Intensity => Field::Intensity,
        RecordName::IsIntensityInvalid => Field::IntInvalid,
        RecordName::ColorRed => Field::Red,
        RecordName::ColorGreen => Field::Green,
        RecordName::ColorBlue => Field::Blue,
        RecordName::IsColorInvalid => Field::ColInvalid,
        RecordName::RowIndex => Field::Row,
        RecordName::ColumnIndex => Field::Col,
        RecordName::ReturnIndex => Field::RetIdx,
        RecordName::ReturnCount => Field::RetCnt,
        RecordName::TimeStamp => Field::Time,
        RecordName::IsTimeStampInvalid => Field::TimeInvalid,
        RecordName::Unknown { namespace, name } => {
            let is_nor = namespace == "nor" || nor_uri.is_some_and(|u| u == namespace);
            match (is_nor, name.as_str()) {
                (true, "normalX") if pf.normal_x => Field::NormX,
                (true, "normalY") if pf.normal_y => Field::NormY,
                (true, "normalZ") if pf.normal_z => Field::NormZ,
                _ => Field::Other,
            }
        }
    }
}

/// Value as a double, scaled integers scaled (libE57Format, scaled = true).
fn as_f64(v: &RecordValue, dt: &RecordDataType) -> f64 {
    v.to_f64(dt).unwrap_or(0.0)
}

/// Value as an integer: raw integer for Integer/ScaledInteger (no scaling),
/// truncation for floating-point nodes.
fn as_i64_raw(v: &RecordValue) -> i64 {
    match v {
        RecordValue::Integer(i) | RecordValue::ScaledInteger(i) => *i,
        RecordValue::Single(s) => *s as i64,
        RecordValue::Double(d) => *d as i64,
    }
}

#[derive(Default, Clone, Copy)]
struct Vals {
    cart: [f64; 3],
    sph: [f64; 3],
    intensity: f64,
    time: f64,
    rgb: [u16; 3],
    row: i32,
    col: i32,
    ret_idx: i8,
    ret_cnt: i8,
    normal: [f32; 3],
    inv_cart: i8,
    inv_sph: i8,
    inv_int: i8,
    inv_col: i8,
    inv_time: i8,
}

const E57_CHUNK: usize = 65536;

pub fn read(
    path: &Path,
    src: &SourceInfo,
    ctx: &Ctx,
    cb: &mut dyn FnMut(PointSet, i64) -> Result<()>,
) -> Result<()> {
    let meta = read_meta(path)?;
    if meta.scans.is_empty() {
        return Err("E57 file has no scans".into());
    }
    let total_pts: i64 = meta.scans.iter().map(|d| d.point_count).sum();
    ctx.info(&format!("E57: {} scans, {} pts — {}", meta.scans.len(), total_pts, path.display()));
    let origin = src.read_origin.unwrap_or(meta.scans[0].pose.tr);

    let stride = src.attr_record_stride() as usize;
    let want_attr = src.schema == AttrSchema::CanonicalE57 && stride > 0;
    let mask = src.canon_field_mask;
    let off = |f: u32| if want_attr { e57_field_offset(mask, f) } else { None };
    let (o_cart, o_sph, o_time, o_int) = (off(E57F_CARTESIAN), off(E57F_SPHERICAL), off(E57F_TIMESTAMP), off(E57F_INTENSITY));
    let (o_norm, o_rc, o_col, o_scan) = (off(E57F_NORMALS), off(E57F_ROWCOL), off(E57F_COLOR_RGB16), off(E57F_SCAN_INDEX));
    let (o_ret, o_flags) = (off(E57F_RETURNS), off(E57F_INVALID_FLAGS));
    if want_attr && stride < src.attr_stride as usize {
        return Err("Attribute stride smaller than the canonical E57 record".into());
    }

    let mut reader = E57Reader::from_file(path).map_err(|e| format!("E57 error: {e}"))?;
    let pcs = reader.pointclouds();
    if pcs.len() != meta.scans.len() {
        return Err(format!(
            "E57 scan count disagrees between the XML ({}) and the reader ({})",
            meta.scans.len(),
            pcs.len()
        ));
    }

    let mut global_index: u64 = 0;
    let mut emitted: i64 = 0;
    for (s, (pc, hdr)) in pcs.iter().zip(meta.scans.iter()).enumerate() {
        let pf = &hdr.point_fields;
        let q = hdr.pose.rot;
        let pt = hdr.pose.tr;
        let has_cart = pf.cartesian_x && pf.cartesian_y && pf.cartesian_z;
        let has_sph = pf.spherical_range && pf.spherical_azimuth && pf.spherical_elevation;
        let has_color = pf.color_red || pf.color_green || pf.color_blue || hdr.color_limits[1] > 0.0;
        let z_min = hdr.cartesian_bounds[4];
        let z_max = hdr.cartesian_bounds[5];
        let z_rng = if z_max > z_min { z_max - z_min } else { 1.0 };

        let fields: Vec<(Field, RecordDataType)> = pc
            .prototype
            .iter()
            .map(|r| (field_of(&r.name, pf, meta.nor_prefix_uri.as_deref()), r.data_type.clone()))
            .collect();

        let iter = reader.pointcloud_raw(pc).map_err(|e| format!("E57 error: {e}"))?;
        let mut batch = PointSet::with_stride(stride as u32);
        batch.reserve(E57_CHUNK);
        let mut in_chunk = 0usize;

        for rec in iter {
            let values = rec.map_err(|e| format!("E57 error in scan {s}: {e}"))?;
            if values.len() != fields.len() {
                return Err(format!("E57 scan {s}: record has {} values, prototype {}", values.len(), fields.len()));
            }
            let mut v = Vals::default();
            for ((f, dt), val) in fields.iter().zip(values.iter()) {
                match f {
                    Field::CartX => v.cart[0] = as_f64(val, dt),
                    Field::CartY => v.cart[1] = as_f64(val, dt),
                    Field::CartZ => v.cart[2] = as_f64(val, dt),
                    Field::SphR => v.sph[0] = as_f64(val, dt),
                    Field::SphA => v.sph[1] = as_f64(val, dt),
                    Field::SphE => v.sph[2] = as_f64(val, dt),
                    Field::Intensity => v.intensity = as_f64(val, dt),
                    Field::Time => v.time = as_f64(val, dt),
                    Field::Red => v.rgb[0] = as_f64(val, dt) as u16,
                    Field::Green => v.rgb[1] = as_f64(val, dt) as u16,
                    Field::Blue => v.rgb[2] = as_f64(val, dt) as u16,
                    Field::Row => v.row = as_i64_raw(val) as i32,
                    Field::Col => v.col = as_i64_raw(val) as i32,
                    Field::RetIdx => v.ret_idx = as_i64_raw(val) as i8,
                    Field::RetCnt => v.ret_cnt = as_i64_raw(val) as i8,
                    Field::NormX => v.normal[0] = as_f64(val, dt) as f32,
                    Field::NormY => v.normal[1] = as_f64(val, dt) as f32,
                    Field::NormZ => v.normal[2] = as_f64(val, dt) as f32,
                    Field::CartInvalid => v.inv_cart = as_i64_raw(val) as i8,
                    Field::SphInvalid => v.inv_sph = as_i64_raw(val) as i8,
                    Field::IntInvalid => v.inv_int = as_i64_raw(val) as i8,
                    Field::ColInvalid => v.inv_col = as_i64_raw(val) as i8,
                    Field::TimeInvalid => v.inv_time = as_i64_raw(val) as i8,
                    Field::Other => {}
                }
            }
            let my_index = global_index + in_chunk as u64;
            in_chunk += 1;

            let local = if has_cart {
                v.cart
            } else if has_sph {
                let (r, az, el) = (v.sph[0], v.sph[1], v.sph[2]);
                let ce = el.cos();
                [r * ce * az.cos(), r * ce * az.sin(), r * el.sin()]
            } else {
                [0.0; 3]
            };
            let skip = (pf.cartesian_invalid_state && v.inv_cart != 0)
                || (!has_cart && pf.spherical_invalid_state && v.inv_sph != 0);
            let rot = rotate(&q, local);
            let g = [rot[0] + pt[0], rot[1] + pt[1], rot[2] + pt[2]];

            let (r, gg, b) = if has_color && !(pf.is_color_invalid && v.inv_col != 0) {
                (scale8(v.rgb[0]), scale8(v.rgb[1]), scale8(v.rgb[2]))
            } else {
                elev_color(((g[2] - z_min) / z_rng) as f32)
            };

            // Invalid returns are kept when the archive records the flag:
            // dropping one would shift the scan's row/column grid.
            if !(skip && !(want_attr && (mask & E57F_INVALID_FLAGS) != 0)) {
                let p = Point3f {
                    x: (g[0] - origin[0]) as f32,
                    y: (g[1] - origin[1]) as f32,
                    z: (g[2] - origin[2]) as f32,
                    r,
                    g: gg,
                    b,
                    pad: 0,
                };
                if want_attr {
                    let at0 = batch.attr.len();
                    batch.attr.resize(at0 + stride, 0);
                    let a = &mut batch.attr[at0..];
                    let put = |a: &mut [u8], at: usize, bytes: &[u8]| a[at..at + bytes.len()].copy_from_slice(bytes);
                    if let (Some(o), true) = (o_cart, has_cart) {
                        for k in 0..3 {
                            put(a, o + 8 * k, &local[k].to_le_bytes());
                        }
                    }
                    if let (Some(o), true) = (o_sph, has_sph) {
                        for k in 0..3 {
                            put(a, o + 8 * k, &v.sph[k].to_le_bytes());
                        }
                    }
                    if let (Some(o), true) = (o_time, pf.time_stamp) {
                        put(a, o, &v.time.to_le_bytes());
                    }
                    if let (Some(o), true) = (o_int, pf.intensity) {
                        put(a, o, &v.intensity.to_le_bytes());
                    }
                    if let (Some(o), true) = (o_norm, pf.normal_x) {
                        for k in 0..3 {
                            put(a, o + 4 * k, &v.normal[k].to_le_bytes());
                        }
                    }
                    if let Some(o) = o_rc {
                        put(a, o, &v.row.to_le_bytes());
                        put(a, o + 4, &v.col.to_le_bytes());
                    }
                    if let Some(o) = o_col {
                        for k in 0..3 {
                            put(a, o + 2 * k, &v.rgb[k].to_le_bytes());
                        }
                    }
                    if let Some(o) = o_scan {
                        put(a, o, &(s as u16).to_le_bytes());
                    }
                    if let Some(o) = o_ret {
                        a[o] = v.ret_idx as u8;
                        a[o + 1] = v.ret_cnt as u8;
                    }
                    if let Some(o) = o_flags {
                        a[o] = v.inv_cart as u8;
                        a[o + 1] = v.inv_sph as u8;
                        a[o + 2] = v.inv_int as u8;
                        a[o + 3] = v.inv_col as u8;
                        a[o + 4] = v.inv_time as u8;
                    }
                    if src.store_source_index {
                        let at = src.attr_stride as usize;
                        put(a, at, &my_index.to_le_bytes());
                    }
                    batch.xyz.push(p);
                } else {
                    batch.xyz.push(p);
                }
            }

            if in_chunk == E57_CHUNK {
                global_index += in_chunk as u64;
                in_chunk = 0;
                emitted += batch.len() as i64;
                let full = std::mem::replace(&mut batch, PointSet::with_stride(stride as u32));
                batch.reserve(E57_CHUNK);
                cb(full, total_pts)?;
            }
        }
        global_index += in_chunk as u64;
        if !batch.is_empty() {
            emitted += batch.len() as i64;
            cb(batch, total_pts)?;
        }
    }
    ctx.info(&format!("E57: read {emitted} points ({global_index} records)"));
    Ok(())
}
