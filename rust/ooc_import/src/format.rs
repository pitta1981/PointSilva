//! The OOC1 v3 on-disk contract, mirrored from `OocFormat.h` / `ICloudSource.h`.
//!
//! Every on-disk structure is serialised field by field in explicit
//! little-endian order instead of being transmuted from memory. That costs a
//! copy of each node's payload on its way to the file, and buys two things:
//! no `unsafe` reinterpretation of memory anywhere in the writer, and a file
//! layout that is spelled out here byte by byte rather than depending on the
//! compiler's struct layout.

pub const OOC_MAGIC: u32 = 0x434F_4F31; // 'OOC1'
pub const OOC_VERSION: u32 = 3;

pub const HEADER_BYTES: u64 = 256;
pub const NODE_DESC_BYTES: u64 = 80;
pub const NODE_ATTR_BYTES: u64 = 16;
pub const BLOB_ENTRY_BYTES: u64 = 32;
pub const POINT_BYTES: u64 = 16;

pub const fn ooc_tag(a: u8, b: u8, c: u8, d: u8) -> u32 {
    (a as u32) | ((b as u32) << 8) | ((c as u32) << 16) | ((d as u32) << 24)
}

#[allow(non_upper_case_globals)]
pub mod tag {
    use super::ooc_tag;
    pub const LasHeader: u32 = ooc_tag(b'L', b'A', b'S', b'H');
    pub const LasVlrs: u32 = ooc_tag(b'L', b'A', b'S', b'V');
    pub const LasEvlrs: u32 = ooc_tag(b'L', b'A', b'S', b'E');
    pub const E57Xml: u32 = ooc_tag(b'E', b'5', b'7', b'X');
    pub const E57Scans: u32 = ooc_tag(b'E', b'5', b'7', b'S');
    pub const E57Images: u32 = ooc_tag(b'E', b'5', b'7', b'I');
    pub const E57ImgData: u32 = ooc_tag(b'E', b'5', b'7', b'D');
    pub const Wkt: u32 = ooc_tag(b'W', b'K', b'T', b' ');
    pub const Manifest: u32 = ooc_tag(b'S', b'R', b'C', b'M');
    pub const AttrSchema: u32 = ooc_tag(b'A', b'T', b'S', b'C');
    /// Multi-source files only: JSON list of the merged sources (see merge.rs).
    pub const SourceList: u32 = ooc_tag(b'S', b'R', b'C', b'L');
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[repr(u32)]
pub enum AttrSchema {
    #[default]
    None = 0,
    RawLas = 1,
    CanonicalE57 = 2,
    /// Several sources merged into one file: every record starts with a
    /// MULTI_RECORD_HEADER (u16 source id + 6 reserved bytes), followed by
    /// that source's own record (RawLas / CanonicalE57 / nothing), zero-padded
    /// to a common length. See merge.rs.
    Multi = 3,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[repr(u32)]
pub enum SourceFormat {
    #[default]
    Unknown = 0,
    Las = 1,
    Laz = 2,
    E57 = 3,
    /// Merged from several sources; each one's format is in the SRCL blob.
    Multi = 4,
}

impl AttrSchema {
    pub fn from_u32(v: u32) -> Option<AttrSchema> {
        Some(match v {
            0 => AttrSchema::None,
            1 => AttrSchema::RawLas,
            2 => AttrSchema::CanonicalE57,
            3 => AttrSchema::Multi,
            _ => return None,
        })
    }
}

impl SourceFormat {
    pub fn from_u32(v: u32) -> SourceFormat {
        match v {
            1 => SourceFormat::Las,
            2 => SourceFormat::Laz,
            3 => SourceFormat::E57,
            4 => SourceFormat::Multi,
            _ => SourceFormat::Unknown,
        }
    }
}

/// Bytes in front of the source's own record in a Multi attribute record:
/// u16 source id (little-endian) at offset 0, then 6 reserved zero bytes, so
/// the source record keeps the 8-byte alignment it has on its own.
pub const MULTI_RECORD_HEADER: u32 = 8;

/// Stored record of one source in a Multi file: the 8-byte header, the
/// source's own record rounded up to 8, and the source index when stored.
pub fn multi_source_stride(own_record: u32, store_index: bool) -> u32 {
    MULTI_RECORD_HEADER + ((own_record + 7) & !7) + if store_index { 8 } else { 0 }
}

/// Sources a Multi file can hold. The id also goes into Point3f::pad, which is
/// one byte, so 255 (ids 0..=254) is the ceiling.
pub const MAX_SOURCES: usize = 255;

/// Blob flags for a blob that belongs to source `id` of a Multi file: the
/// source's own flags (an E57 image index, say) in the low 16 bits, id + 1 in
/// the high 16. Global blobs keep a zero high half, so the two never collide.
pub fn source_blob_flags(id: usize, own_flags: u32) -> u32 {
    (((id as u32) + 1) << 16) | (own_flags & 0xFFFF)
}

pub const ATTR_FLAG_SOURCE_INDEX: u32 = 1;
/// Multi files: each node's attribute block is a run table followed by one
/// run of records per source, each at that source's own record stride (see
/// write_node_payload). Always set together with AttrSchema::Multi.
pub const ATTR_FLAG_SOURCE_RUNS: u32 = 2;

/// Run-table layout of a Multi node block:
///   u32 runCount, u32 0, then runCount × { u16 source id, u16 0, u32 count },
/// then the runs' records, in run order. Every part is a multiple of 8 bytes.
pub const RUN_HEADER_BYTES: u64 = 8;
pub const RUN_ENTRY_BYTES: u64 = 8;

// ── Canonical E57 field set (OocE57Field) ────────────────────────────────────
pub const E57F_CARTESIAN: u32 = 1 << 0;
pub const E57F_SPHERICAL: u32 = 1 << 1;
pub const E57F_TIMESTAMP: u32 = 1 << 2;
pub const E57F_INTENSITY: u32 = 1 << 3;
pub const E57F_NORMALS: u32 = 1 << 4;
pub const E57F_ROWCOL: u32 = 1 << 5;
pub const E57F_COLOR_RGB16: u32 = 1 << 6;
pub const E57F_SCAN_INDEX: u32 = 1 << 7;
pub const E57F_RETURNS: u32 = 1 << 8;
pub const E57F_INVALID_FLAGS: u32 = 1 << 9;
pub const E57F_COUNT: u32 = 10;

pub fn e57_field_size(bit_index: u32) -> u32 {
    match bit_index {
        0 | 1 => 24,
        2 | 3 => 8,
        4 => 12,
        5 => 8,
        6 => 6,
        7 | 8 => 2,
        9 => 5,
        _ => 0,
    }
}

pub fn e57_field_name(bit_index: u32) -> &'static str {
    match bit_index {
        0 => "cartesian",
        1 => "spherical",
        2 => "timeStamp",
        3 => "intensity",
        4 => "normals",
        5 => "rowColumn",
        6 => "colorRgb16",
        7 => "scanIndex",
        8 => "returns",
        9 => "invalidFlags",
        _ => "?",
    }
}

/// Byte offset of `field` inside the packed record, or `None` when absent.
pub fn e57_field_offset(mask: u32, field: u32) -> Option<usize> {
    if mask & field == 0 {
        return None;
    }
    let mut off = 0usize;
    for b in 0..E57F_COUNT {
        let bit = 1u32 << b;
        if bit == field {
            return Some(off);
        }
        if mask & bit != 0 {
            off += e57_field_size(b) as usize;
        }
    }
    None
}

/// Packed record size for a mask, rounded up to 8.
pub fn e57_record_size(mask: u32) -> u32 {
    let mut sz = 0u32;
    for b in 0..E57F_COUNT {
        if mask & (1 << b) != 0 {
            sz += e57_field_size(b);
        }
    }
    (sz + 7) & !7
}

// ── Point3f ──────────────────────────────────────────────────────────────────
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Point3f {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub r: u8,
    pub g: u8,
    pub b: u8,
    pub pad: u8,
}

impl Point3f {
    pub fn to_bytes(&self) -> [u8; 16] {
        let mut o = [0u8; 16];
        o[0..4].copy_from_slice(&self.x.to_le_bytes());
        o[4..8].copy_from_slice(&self.y.to_le_bytes());
        o[8..12].copy_from_slice(&self.z.to_le_bytes());
        o[12] = self.r;
        o[13] = self.g;
        o[14] = self.b;
        o[15] = self.pad;
        o
    }

    pub fn from_bytes(b: &[u8]) -> Point3f {
        let f = |i: usize| f32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]]);
        Point3f { x: f(0), y: f(4), z: f(8), r: b[12], g: b[13], b: b[14], pad: b[15] }
    }

    /// Bitwise equality, as the C++ code's memcmp: NaN == NaN when the bits agree.
    pub fn bits_eq(&self, o: &Point3f) -> bool {
        self.to_bytes() == o.to_bytes()
    }
}

/// Serialises points into `out` (cleared first), 16 bytes each.
pub fn points_to_bytes(pts: &[Point3f], out: &mut Vec<u8>) {
    out.clear();
    out.reserve(pts.len() * 16);
    for p in pts {
        out.extend_from_slice(&p.to_bytes());
    }
}

// ── NodeDesc (80 B) ──────────────────────────────────────────────────────────
#[derive(Clone, Copy, Debug)]
pub struct NodeDesc {
    pub data_offset: u64,
    pub point_count: u32,
    pub child_mask: u8,
    pub child_idx: [i32; 8],
    pub bmin: [f32; 3],
    pub bmax: [f32; 3],
    pub level: i32,
    pub self_idx: i32,
}

impl Default for NodeDesc {
    fn default() -> Self {
        NodeDesc {
            data_offset: 0,
            point_count: 0,
            child_mask: 0,
            child_idx: [-1; 8],
            bmin: [0.0; 3],
            bmax: [0.0; 3],
            level: 0,
            self_idx: 0,
        }
    }
}

/// Little-endian field readers for the parsers below (`b` is long enough:
/// callers slice exactly one record).
fn rd_u32(b: &[u8], o: usize) -> u32 {
    u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]])
}
fn rd_i32(b: &[u8], o: usize) -> i32 {
    rd_u32(b, o) as i32
}
fn rd_f32(b: &[u8], o: usize) -> f32 {
    f32::from_bits(rd_u32(b, o))
}
fn rd_u64(b: &[u8], o: usize) -> u64 {
    let mut a = [0u8; 8];
    a.copy_from_slice(&b[o..o + 8]);
    u64::from_le_bytes(a)
}
fn rd_f64(b: &[u8], o: usize) -> f64 {
    f64::from_bits(rd_u64(b, o))
}

impl NodeDesc {
    /// Parses one 80-byte on-disk record (the inverse of write_to).
    pub fn from_bytes(b: &[u8]) -> NodeDesc {
        let mut child_idx = [0i32; 8];
        for (c, v) in child_idx.iter_mut().enumerate() {
            *v = rd_i32(b, 16 + 4 * c);
        }
        NodeDesc {
            data_offset: rd_u64(b, 0),
            point_count: rd_u32(b, 8),
            child_mask: b[12],
            child_idx,
            bmin: [rd_f32(b, 48), rd_f32(b, 52), rd_f32(b, 56)],
            bmax: [rd_f32(b, 60), rd_f32(b, 64), rd_f32(b, 68)],
            level: rd_i32(b, 72),
            self_idx: rd_i32(b, 76),
        }
    }

    pub fn write_to(&self, out: &mut Vec<u8>) {
        out.extend_from_slice(&self.data_offset.to_le_bytes());
        out.extend_from_slice(&self.point_count.to_le_bytes());
        out.push(self.child_mask);
        out.extend_from_slice(&[0u8; 3]);
        for c in &self.child_idx {
            out.extend_from_slice(&c.to_le_bytes());
        }
        for v in &self.bmin {
            out.extend_from_slice(&v.to_le_bytes());
        }
        for v in &self.bmax {
            out.extend_from_slice(&v.to_le_bytes());
        }
        out.extend_from_slice(&self.level.to_le_bytes());
        out.extend_from_slice(&self.self_idx.to_le_bytes());
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct NodeAttrDesc {
    pub attr_offset: u64,
    pub attr_count: u32,
    /// Multi (source runs) only: the node block's size / 8; 0 otherwise.
    pub block_bytes8: u32,
}

impl NodeAttrDesc {
    pub fn from_bytes(b: &[u8]) -> NodeAttrDesc {
        NodeAttrDesc { attr_offset: rd_u64(b, 0), attr_count: rd_u32(b, 8), block_bytes8: rd_u32(b, 12) }
    }

    pub fn write_to(&self, out: &mut Vec<u8>) {
        out.extend_from_slice(&self.attr_offset.to_le_bytes());
        out.extend_from_slice(&self.attr_count.to_le_bytes());
        out.extend_from_slice(&self.block_bytes8.to_le_bytes());
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct BlobEntry {
    pub tag: u32,
    pub flags: u32,
    pub offset: u64,
    pub size: u64,
}

impl BlobEntry {
    pub fn from_bytes(b: &[u8]) -> BlobEntry {
        BlobEntry { tag: rd_u32(b, 0), flags: rd_u32(b, 4), offset: rd_u64(b, 8), size: rd_u64(b, 16) }
    }

    pub fn write_to(&self, out: &mut Vec<u8>) {
        out.extend_from_slice(&self.tag.to_le_bytes());
        out.extend_from_slice(&self.flags.to_le_bytes());
        out.extend_from_slice(&self.offset.to_le_bytes());
        out.extend_from_slice(&self.size.to_le_bytes());
        out.extend_from_slice(&0u64.to_le_bytes());
    }
}

// ── OocHeader (256 B) ────────────────────────────────────────────────────────
#[derive(Clone, Debug, Default)]
pub struct OocHeader {
    pub total_points: u64,
    pub global_bmin: [f32; 3],
    pub global_bmax: [f32; 3],
    pub node_count: u32,
    pub internal_max: u32,
    pub leaf_max: u32,
    pub max_level: u32,
    pub origin: [f64; 3],
    pub attr_table_offset: u64,
    pub attr_bytes_total: u64,
    pub blob_dir_offset: u64,
    pub blob_count: u32,
    pub attr_schema: u32,
    pub attr_stride: u32,
    pub attr_flags: u32,
    pub canon_field_mask: u32,
    pub source_format: u32,
    pub source_point_rec_len: u32,
    pub source_point_format: u32,
    /// Multi-source files: number of merged sources (reservedV3[0] before).
    /// Non-zero also means Point3f::pad holds each point's source id.
    pub source_count: u32,
}

/// Header sizes of the layouts that have existed: the node table starts right
/// after the header, so this is also where it begins (oocHeaderSizeForVersion).
pub fn header_size_for_version(version: u32) -> Option<u64> {
    match version {
        1 => Some(48),
        2 => Some(64),
        3 => Some(HEADER_BYTES),
        _ => None,
    }
}

/// Build parameters a v1 file was written with (OocBuildParams::v1Defaults):
/// v1 recorded none, and the builder of the time had them hard-coded.
pub const V1_PARAMS: BuildParams = BuildParams { internal_max: 8000, leaf_max: 50000, max_level: 10 };

impl OocHeader {
    /// Parses a header of any known version, normalised to the v3 fields: a
    /// v1/v2 file reports no origin, attributes or blobs (all zero), and a v1
    /// file the parameters in V1_PARAMS. `b` holds at least the first
    /// header_size_for_version(version) bytes. Returns (header, version).
    pub fn parse(b: &[u8]) -> Result<(OocHeader, u32), String> {
        if b.len() < 8 {
            return Err("truncated header".into());
        }
        if rd_u32(b, 0) != OOC_MAGIC {
            return Err("not an OOC1 file (bad magic)".into());
        }
        let version = rd_u32(b, 4);
        let size = header_size_for_version(version)
            .ok_or_else(|| format!("OOC format version {version} is not supported"))?;
        if (b.len() as u64) < size {
            return Err("truncated header".into());
        }
        let mut h = OocHeader {
            total_points: rd_u64(b, 8),
            global_bmin: [rd_f32(b, 16), rd_f32(b, 20), rd_f32(b, 24)],
            global_bmax: [rd_f32(b, 28), rd_f32(b, 32), rd_f32(b, 36)],
            node_count: rd_u32(b, 40),
            ..Default::default()
        };
        if version == 1 {
            h.internal_max = V1_PARAMS.internal_max;
            h.leaf_max = V1_PARAMS.leaf_max;
            h.max_level = V1_PARAMS.max_level;
            return Ok((h, version));
        }
        h.internal_max = rd_u32(b, 44);
        h.leaf_max = rd_u32(b, 48);
        h.max_level = rd_u32(b, 52);
        if version == 2 {
            return Ok((h, version));
        }
        h.origin = [rd_f64(b, 64), rd_f64(b, 72), rd_f64(b, 80)];
        h.attr_table_offset = rd_u64(b, 88);
        h.attr_bytes_total = rd_u64(b, 96);
        h.blob_dir_offset = rd_u64(b, 104);
        h.blob_count = rd_u32(b, 112);
        h.attr_schema = rd_u32(b, 116);
        h.attr_stride = rd_u32(b, 120);
        h.attr_flags = rd_u32(b, 124);
        h.canon_field_mask = rd_u32(b, 128);
        h.source_format = rd_u32(b, 132);
        h.source_point_rec_len = rd_u32(b, 136);
        h.source_point_format = rd_u32(b, 140);
        h.source_count = rd_u32(b, 144);
        Ok((h, version))
    }

    pub fn to_bytes(&self) -> Vec<u8> {
        let mut o = Vec::with_capacity(HEADER_BYTES as usize);
        o.extend_from_slice(&OOC_MAGIC.to_le_bytes());
        o.extend_from_slice(&OOC_VERSION.to_le_bytes());
        o.extend_from_slice(&self.total_points.to_le_bytes());
        for v in &self.global_bmin {
            o.extend_from_slice(&v.to_le_bytes());
        }
        for v in &self.global_bmax {
            o.extend_from_slice(&v.to_le_bytes());
        }
        o.extend_from_slice(&self.node_count.to_le_bytes());
        o.extend_from_slice(&self.internal_max.to_le_bytes());
        o.extend_from_slice(&self.leaf_max.to_le_bytes());
        o.extend_from_slice(&self.max_level.to_le_bytes());
        o.extend_from_slice(&[0u8; 8]); // reservedV2[2]
        for v in &self.origin {
            o.extend_from_slice(&v.to_le_bytes());
        }
        o.extend_from_slice(&self.attr_table_offset.to_le_bytes());
        o.extend_from_slice(&self.attr_bytes_total.to_le_bytes());
        o.extend_from_slice(&self.blob_dir_offset.to_le_bytes());
        o.extend_from_slice(&self.blob_count.to_le_bytes());
        o.extend_from_slice(&self.attr_schema.to_le_bytes());
        o.extend_from_slice(&self.attr_stride.to_le_bytes());
        o.extend_from_slice(&self.attr_flags.to_le_bytes());
        o.extend_from_slice(&self.canon_field_mask.to_le_bytes());
        o.extend_from_slice(&self.source_format.to_le_bytes());
        o.extend_from_slice(&self.source_point_rec_len.to_le_bytes());
        o.extend_from_slice(&self.source_point_format.to_le_bytes());
        o.extend_from_slice(&self.source_count.to_le_bytes());
        o.resize(HEADER_BYTES as usize, 0); // reservedV3[27]
        o
    }
}

// ── Source description (OocSourceInfo) ───────────────────────────────────────
#[derive(Clone, Debug, Default)]
pub struct OocBlob {
    pub tag: u32,
    pub flags: u32,
    pub data: Vec<u8>,
}

#[derive(Clone, Debug, Default)]
pub struct SourceInfo {
    pub format: SourceFormat,
    pub schema: AttrSchema,
    /// Per-point attribute bytes WITHOUT the optional source index.
    pub attr_stride: u32,
    pub canon_field_mask: u32,
    pub las_record_len: u32,
    pub las_point_format: u32,
    pub store_source_index: bool,
    pub origin: [f64; 3],
    pub crs_wkt: String,
    pub blobs: Vec<OocBlob>,
    /// Origin the reader subtracts instead of the source's own (merge: the
    /// common origin of all sources). None = the source's own, as always.
    pub read_origin: Option<[f64; 3]>,
    /// Multi-source files: number of sources (written to the header).
    pub source_count: u32,
    /// Multi-source files: each source's stored record stride in the FILE
    /// (multi_source_stride). The builder itself moves records padded to
    /// attr_record_stride(); the writer compacts them per node.
    pub multi_strides: Vec<u32>,
    /// Optional per-point flags carried through a build, never written into records.
    pub mask_collector: Option<std::sync::Arc<crate::mask::MaskCollector>>,
}

impl SourceInfo {
    pub fn attr_record_stride(&self) -> u32 {
        if self.schema == AttrSchema::None {
            return 0;
        }
        self.attr_stride + if self.store_source_index { 8 } else { 0 }
    }
    pub fn has_attributes(&self) -> bool {
        self.attr_record_stride() != 0
    }

    pub fn build_record_stride(&self) -> u32 {
        self.attr_record_stride() + if self.mask_collector.is_some() { 8 } else { 0 }
    }
}

/// Result of a header-only bounding-box peek (BboxInfo).
#[derive(Clone, Copy, Debug, Default)]
pub struct BboxInfo {
    pub bmin: [f32; 3],
    pub bmax: [f32; 3],
    pub estimated_points: i64,
    pub valid: bool,
}

/// Octree shape parameters (OocBuildParams).
#[derive(Clone, Copy, Debug)]
pub struct BuildParams {
    pub internal_max: u32,
    pub leaf_max: u32,
    pub max_level: u32,
}

impl Default for BuildParams {
    fn default() -> Self {
        BuildParams { internal_max: 8000, leaf_max: 50000, max_level: 10 }
    }
}

pub const INTERACT_BUDGET_FLOOR_POINTS: u32 = 300_000;

/// Same rules and messages as OocCloud::validateBuildParams.
pub fn validate_build_params(p: &BuildParams) -> Result<(), String> {
    if p.internal_max < 1 {
        return Err("Internal-node sample must be at least 1 point.".into());
    }
    if p.leaf_max < 1 {
        return Err("Leaf capacity must be at least 1 point.".into());
    }
    if p.max_level < 1 {
        return Err("Depth cap must be at least 1.".into());
    }
    if p.internal_max >= p.leaf_max {
        return Err(format!(
            "Internal-node sample ({}) must be smaller than leaf capacity ({}).",
            p.internal_max, p.leaf_max
        ));
    }
    if p.internal_max > INTERACT_BUDGET_FLOOR_POINTS {
        return Err(format!(
            "Internal-node sample ({}) exceeds the smallest interactive draw budget ({} points).",
            p.internal_max, INTERACT_BUDGET_FLOOR_POINTS
        ));
    }
    if p.max_level > 24 {
        return Err(format!(
            "Depth cap of {} is past the float32 precision limit (24).",
            p.max_level
        ));
    }
    Ok(())
}

// ── PointSet — points and their attribute records, moved as one ──────────────
#[derive(Clone, Debug, Default)]
pub struct PointSet {
    pub xyz: Vec<Point3f>,
    pub attr: Vec<u8>,
    pub stride: u32,
}

impl PointSet {
    pub fn with_stride(stride: u32) -> Self {
        PointSet { xyz: Vec::new(), attr: Vec::new(), stride }
    }
    pub fn len(&self) -> usize {
        self.xyz.len()
    }
    pub fn is_empty(&self) -> bool {
        self.xyz.is_empty()
    }
    pub fn reserve(&mut self, n: usize) {
        self.xyz.reserve(n);
        if self.stride != 0 {
            self.attr.reserve(n * self.stride as usize);
        }
    }
    pub fn attr_at(&self, i: usize) -> &[u8] {
        let s = self.stride as usize;
        &self.attr[i * s..(i + 1) * s]
    }
    pub fn push(&mut self, p: Point3f, attr: &[u8]) {
        self.xyz.push(p);
        if self.stride != 0 {
            self.attr.extend_from_slice(attr);
        }
    }
    pub fn append_from(&mut self, src: &PointSet, i: usize) {
        self.xyz.push(src.xyz[i]);
        if self.stride != 0 {
            self.attr.extend_from_slice(src.attr_at(i));
        }
    }
    pub fn extend(&mut self, other: PointSet) {
        if self.xyz.is_empty() && self.attr.is_empty() {
            self.xyz = other.xyz;
            self.attr = other.attr;
            return;
        }
        self.xyz.extend_from_slice(&other.xyz);
        if self.stride != 0 {
            self.attr.extend_from_slice(&other.attr);
        }
    }
    /// True when the attribute array is exactly len × stride bytes.
    pub fn is_consistent(&self) -> bool {
        self.attr.len() == self.xyz.len() * self.stride as usize
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn header_round_trip() {
        let h = OocHeader {
            total_points: 123_456_789_012,
            global_bmin: [-1.5, 2.0, -3.25],
            global_bmax: [4.0, 5.5, 6.75],
            node_count: 4321,
            internal_max: 8000,
            leaf_max: 50000,
            max_level: 12,
            origin: [500_000.125, 4_500_000.5, 12.0],
            attr_table_offset: 1 << 20,
            attr_bytes_total: 999,
            blob_dir_offset: 1 << 33,
            blob_count: 7,
            attr_schema: 3,
            attr_stride: 48,
            attr_flags: 3,
            canon_field_mask: 0x41,
            source_format: 4,
            source_point_rec_len: 26,
            source_point_format: 2,
            source_count: 5,
        };
        let b = h.to_bytes();
        let (p, v) = OocHeader::parse(&b).unwrap();
        assert_eq!(v, 3);
        assert_eq!(p.to_bytes(), b);
    }

    #[test]
    fn node_round_trip() {
        let n = NodeDesc {
            data_offset: 0x1234_5678_9ABC,
            point_count: 8000,
            child_mask: 0b1010_0101,
            child_idx: [1, -1, 3, -1, -1, 6, -1, 8],
            bmin: [0.5, -0.25, 1.0],
            bmax: [2.0, 3.0, 4.0],
            level: 3,
            self_idx: 17,
        };
        let mut b = Vec::new();
        n.write_to(&mut b);
        assert_eq!(b.len(), NODE_DESC_BYTES as usize);
        let mut c = Vec::new();
        NodeDesc::from_bytes(&b).write_to(&mut c);
        assert_eq!(b, c);
    }
}
