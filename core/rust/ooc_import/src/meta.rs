//! Format-independent descriptive blobs: the source manifest and the JSON
//! attribute schema (sourceManifest / attrSchemaJson in CloudReader.cpp).

use crate::ctx::{json_blob, now_iso_utc, iso_utc, system_time_secs};
use crate::format::*;
use serde_json::{json, Map, Value};
use std::path::Path;

/// Recorded in the manifest so a file says which importer produced it.
pub const IMPORTED_BY: &str = "PointSilva Core OOC1 v3 importer (Rust)";

pub fn source_manifest(path: &Path, format: &str, point_count: i64) -> Value {
    let name = path.file_name().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
    let md = std::fs::metadata(path).ok();
    let size = md.as_ref().map(|m| m.len()).unwrap_or(0);
    let mtime = md
        .and_then(|m| m.modified().ok())
        .map(|t| iso_utc(system_time_secs(t)))
        .unwrap_or_default();
    json!({
        "sourceFile": name,
        "sourceFormat": format,
        "sourceBytes": size.to_string(),
        "sourceMTime": mtime,
        "pointCount": point_count.to_string(),
        "importedAt": now_iso_utc(),
        "importedBy": IMPORTED_BY,
    })
}

pub fn attr_schema_json(src: &SourceInfo) -> Value {
    let mut s = Map::new();
    s.insert("stride".into(), json!(src.attr_record_stride()));
    match src.schema {
        AttrSchema::RawLas => {
            s.insert("schema".into(), json!("rawLas"));
            s.insert("lasPointFormat".into(), json!(src.las_point_format));
            s.insert("lasRecordLength".into(), json!(src.las_record_len));
            s.insert(
                "note".into(),
                json!("record is the source LAS point data record, verbatim; scale/offset are in the LASH blob"),
            );
        }
        AttrSchema::CanonicalE57 => {
            s.insert("schema".into(), json!("canonicalE57"));
            let mut fields = Vec::new();
            for b in 0..E57F_COUNT {
                let bit = 1u32 << b;
                if src.canon_field_mask & bit == 0 {
                    continue;
                }
                fields.push(json!({
                    "name": e57_field_name(b),
                    "offset": e57_field_offset(src.canon_field_mask, bit).map(|o| o as i64).unwrap_or(-1),
                    "bytes": e57_field_size(b),
                }));
            }
            s.insert("fields".into(), Value::Array(fields));
            s.insert(
                "note".into(),
                json!("cartesian/spherical values are in the SCANNER-LOCAL frame; apply the scan pose from the E57S blob for world space"),
            );
        }
        AttrSchema::Multi => {
            s.insert("schema".into(), json!("multi"));
            s.insert("sourceIdOffset".into(), json!(0));
            s.insert("sourceIdBytes".into(), json!(2));
            s.insert("sourceRecordOffset".into(), json!(MULTI_RECORD_HEADER));
            s.insert("maxSourceRecordBytes".into(), json!(src.attr_stride.saturating_sub(MULTI_RECORD_HEADER)));
            s.insert(
                "note".into(),
                json!("node blocks are a run table (u32 runCount, u32 0, then {u16 source, u16 0, u32 count} per run) followed by one run per source; each record: u16 source id at offset 0 (sources in the SRCL blob), 6 zero bytes, that source's own record rounded up to 8, then the optional u64 source index; record strides per source in SRCL"),
            );
        }
        AttrSchema::None => {
            s.insert("schema".into(), json!("none"));
        }
    }
    if src.store_source_index {
        s.insert(
            "sourceIndex".into(),
            json!({
                "name": "sourceIndex",
                "offset": src.attr_stride,
                "bytes": 8,
                "note": "uint64 index of this point in the source file",
            }),
        );
    }
    Value::Object(s)
}

/// Adds or refreshes the ATSC blob so it matches `src` (setStoreSourceIndex).
pub fn refresh_attr_schema_blob(src: &mut SourceInfo) {
    let data = json_blob(&attr_schema_json(src));
    if let Some(b) = src.blobs.iter_mut().find(|b| b.tag == tag::AttrSchema) {
        b.data = data;
    } else {
        src.blobs.push(OocBlob { tag: tag::AttrSchema, flags: 0, data });
    }
}

/// Changes the source-index choice on an already-probed source, keeping the
/// schema blob in step (CloudReader::setStoreSourceIndex).
pub fn set_store_source_index(src: &mut SourceInfo, on: bool) {
    if src.schema == AttrSchema::None {
        src.store_source_index = false;
        return;
    }
    if src.store_source_index == on {
        return;
    }
    src.store_source_index = on;
    refresh_attr_schema_blob(src);
}
