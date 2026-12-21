#pragma once
#include <cstdint>
#include <cstddef>
#include <vector>
#include <QByteArray>
#include <QString>

// ─────────────────────────────────────────────────────────────────────────────
//  OocFormat.h — the OOC1 v3 on-disk contract
// ─────────────────────────────────────────────────────────────────────────────
//
//   Up to v2, OOC1 was a *visualization* cache: 16-byte Point3f records and a
//   bounding box, with everything else — georeferencing, per-point attributes,
//   the source file's own header — discarded at import. A .ooc could be drawn
//   but never handed to anyone: there was no way back to the data it came from.
//
//   v3 makes it a container. The design keeps the two concerns physically
//   separate rather than merging them into one fat record:
//
//     • the RENDER payload stays exactly what it was — a flat Point3f array per
//       node, memory-mapped, zero-copy. The LOD traversal, the selectors and
//       the classifier are untouched, and a v3 file draws at v2 speed.
//
//     • the ARCHIVE payload sits in a parallel per-node stream that the viewer
//       never touches unless someone asks for it: attributes on demand, export
//       on request. Paying for fidelity only when fidelity is used is what lets
//       one format serve both roles.
//
//   File layout (v3):
//
//       [OocHeader          256 B]
//       [NodeDesc      × nodeCount]      ← unchanged 80 B records
//       [NodeAttrDesc  × nodeCount]      ← v3, 16 B records (absent if no attrs)
//       [padding to 64 B]
//       [point payload]                  ← Point3f, node by node
//       [attribute payload]              ← attrStride bytes/point, node by node
//       [blob payload]                   ← source headers, CRS, E57 XML, images
//       [OocBlobEntry  × blobCount]      ← blob directory, written last
//
//   Everything after the node table is located by absolute offset from the
//   header, so sections can be appended in whatever order the builder finds
//   convenient without the reader caring.

// ── Magic / version ──────────────────────────────────────────────────────────
static constexpr uint32_t OOC_MAGIC   = 0x434F4F31; // 'OOC1'
static constexpr uint32_t OOC_VERSION = 3;          // v3 = attributes + metadata

// Older layouts this build still reads. A v1 file records no build parameters
// and a v1/v2 file records no attributes or origin; both are read as valid,
// simply with the corresponding capabilities reported absent.
static constexpr uint32_t OOC_VERSION_V1 = 1;
static constexpr uint32_t OOC_VERSION_V2 = 2;

// ── 4CC blob tags ────────────────────────────────────────────────────────────
//   Little-endian byte order, so 'LASH' reads as "LASH" in a hex dump.
constexpr uint32_t oocTag(char a, char b, char c, char d)
{
    return  static_cast<uint32_t>(static_cast<uint8_t>(a))
         | (static_cast<uint32_t>(static_cast<uint8_t>(b)) << 8)
         | (static_cast<uint32_t>(static_cast<uint8_t>(c)) << 16)
         | (static_cast<uint32_t>(static_cast<uint8_t>(d)) << 24);
}

namespace OocBlobTag {
    // ── LAS / LAZ provenance ────────────────────────────────────────────────
    //   Stored verbatim, byte for byte. The exporter writes them straight back
    //   out, which is why a round trip does not depend on this code
    //   understanding every field — including the ones it has never heard of.
    constexpr uint32_t LasHeader = oocTag('L','A','S','H');  // public header block
    constexpr uint32_t LasVlrs   = oocTag('L','A','S','V');  // VLR region (CRS lives here)
    constexpr uint32_t LasEvlrs  = oocTag('L','A','S','E');  // EVLR region

    // ── E57 provenance ──────────────────────────────────────────────────────
    constexpr uint32_t E57Xml    = oocTag('E','5','7','X');  // XML section, verbatim
    constexpr uint32_t E57Scans  = oocTag('E','5','7','S');  // JSON: per-scan headers
    constexpr uint32_t E57Images = oocTag('E','5','7','I');  // JSON: Image2D headers
    constexpr uint32_t E57ImgData= oocTag('E','5','7','D');  // one per image; flags = index

    // ── Format-independent ──────────────────────────────────────────────────
    constexpr uint32_t Wkt       = oocTag('W','K','T',' ');  // CRS as WKT text
    constexpr uint32_t Manifest  = oocTag('S','R','C','M');  // JSON: source provenance
    constexpr uint32_t AttrSchema= oocTag('A','T','S','C');  // JSON: attribute layout

    // ── Multi-source files (OocAttrSchema::Multi) ───────────────────────────
    //   JSON list of the merged sources: file, format, per-source record
    //   layout, own origin, point count, world box. Every other blob that
    //   belongs to ONE source carries oocSourceBlobFlags(id, sub) as flags.
    constexpr uint32_t SourceList= oocTag('S','R','C','L');
}

// Flags of a blob belonging to source `id` of a multi-source file: the blob's
// own sub-index (e.g. an E57 image index) in the low 16 bits, id + 1 in the
// high 16. File-wide blobs keep a zero high half, so the two never collide.
inline uint32_t oocSourceBlobFlags(int id, uint32_t sub = 0)
{
    return (static_cast<uint32_t>(id + 1) << 16) | (sub & 0xFFFFu);
}

// ── Blob directory entry (32 B) ──────────────────────────────────────────────
struct OocBlobEntry {
    uint32_t tag;      // one of OocBlobTag
    uint32_t flags;    // tag-specific; used as a sub-index for repeated tags
    uint64_t offset;   // absolute byte offset in the .ooc file
    uint64_t size;     // byte length
    uint64_t reserved; // 0 (room for a compressed/uncompressed size pair)
};
static_assert(sizeof(OocBlobEntry) == 32, "blob directory layout is on-disk");

// A blob in memory, before it is written or after it is read.
struct OocBlob {
    uint32_t   tag   = 0;
    uint32_t   flags = 0;
    QByteArray data;
};

// ── Per-node attribute locator (16 B) ────────────────────────────────────────
//   Parallel to the NodeDesc table rather than merged into it: NodeDesc is the
//   in-memory hot structure shared with the COPC and Potree backends, which
//   have no attribute stream at all. Widening it would tax every LOD traversal
//   in the program to carry two fields that only one backend ever reads.
struct NodeAttrDesc {
    uint64_t attrOffset;   // absolute byte offset of this node's attribute block
    uint32_t attrCount;    // == NodeDesc::pointCount; stored so the pair can be checked
    uint32_t blockBytes8;  // OocAttr_SourceRuns files: block size / 8 (blocks vary
                           // in record size there); 0 in every other file
};
static_assert(sizeof(NodeAttrDesc) == 16, "attr table layout is on-disk");

// ── Attribute schema ─────────────────────────────────────────────────────────
enum class OocAttrSchema : uint32_t {
    None         = 0,   // v1/v2 behaviour: geometry + colour only
    RawLas       = 1,   // the source LAS point record, verbatim
    CanonicalE57 = 2,   // packed E57 fields, layout given by canonFieldMask
    Multi        = 3,   // several merged sources — see "Multi-source files" below
};

enum class OocSourceFormat : uint32_t {
    Unknown = 0,
    Las     = 1,
    Laz     = 2,
    E57     = 3,
    Multi   = 4,        // merged from several sources (formats in the SRCL blob)
};

// ── Multi-source files ───────────────────────────────────────────────────────
//
//   Written by the Rust importer's merge (rust/ooc_import/src/merge.rs):
//   several LAS / E57 files in one octree, in one common local frame, every
//   point remembering which file it came from — twice, for two consumers:
//
//     • Point3f::pad = source id (OocHeader::sourceCount != 0). Free, and seen
//       by anything that reads the render payload, without the attributes.
//
//     • the attribute record (OocAttrSchema::Multi):
//
//         [u16 source id][6 B zero][source's own record, pad to 8][u64 idx]?
//          0               2        kOocMultiRecordHeader
//
//       The source's own record is exactly what a single-source import of
//       that file stores (raw LAS record / canonical E57 record / nothing),
//       so the tail of a Multi record can be handed to the single-source
//       decoders and exporters unchanged. The optional u64 is the point's
//       index in ITS source file.
//
//   Records therefore differ in size from source to source, and are NOT at
//   a fixed stride (OocAttr_SourceRuns): each node's points are grouped by
//   source, and its attribute block is
//
//       u32 runCount, u32 0
//       runCount × { u16 source id, u16 0, u32 count }     (ascending source)
//       the runs' records, run after run, each at its source's stride
//
//   whose size is NodeAttrDesc::blockBytes8 × 8. OocCloud::attrRecords()
//   turns a block into index → record; nothing else should do the arithmetic.
//   OocHeader::attrStride is then the LARGEST source stride, an upper bound.
//
//   Per-source layout and metadata live in the SRCL blob and in blobs flagged
//   with oocSourceBlobFlags().
static constexpr uint32_t kOocMultiRecordHeader = 8;
static constexpr int      kOocMaxSources        = 255;   // id must fit Point3f::pad

// ── Canonical E57 field set ──────────────────────────────────────────────────
//
//   E57 has no fixed point record: every scan declares its own prototype, and
//   two scans in one file may differ. There is therefore nothing to copy
//   "verbatim" the way a LAS record can be. The alternative is a declared
//   layout — a bitmask of present fields, packed in a fixed order, written into
//   the file so a reader needs no knowledge of this enum's numeric values
//   beyond the mask itself (the ATSC blob spells the layout out in JSON).
//
//   Bits are ordered widest-type-first so the packed record needs no internal
//   padding and doubles land on 8-byte boundaries when the record does.
//
//   Coordinates are stored in the SCANNER-LOCAL frame, exactly as they appear
//   in the source file — the pose that maps them to world space lives in the
//   per-scan JSON. Storing the world-space value instead would fold the pose
//   into the data irreversibly and lose the scan's own frame, which is what a
//   registration workflow needs back.
enum OocE57Field : uint32_t {
    E57F_Cartesian    = 1u << 0,   // double  ×3 : x, y, z            (24 B)
    E57F_Spherical    = 1u << 1,   // double  ×3 : range, azim, elev  (24 B)
    E57F_TimeStamp    = 1u << 2,   // double  ×1                      ( 8 B)
    E57F_Intensity    = 1u << 3,   // double  ×1                      ( 8 B)
    E57F_Normals      = 1u << 4,   // float   ×3 : nx, ny, nz         (12 B)
    E57F_RowCol       = 1u << 5,   // int32   ×2 : row, column        ( 8 B)
    E57F_ColorRgb16   = 1u << 6,   // uint16  ×3 : r, g, b            ( 6 B)
    E57F_ScanIndex    = 1u << 7,   // uint16  ×1 : owning Data3D      ( 2 B)
    E57F_Returns      = 1u << 8,   // int8    ×2 : index, count       ( 2 B)
    E57F_InvalidFlags = 1u << 9,   // int8    ×5 : cart/sph/int/col/time (5 B)

    E57F_Count        = 10
};

// Byte width of each field, indexed by bit position.
inline uint32_t oocE57FieldSize(uint32_t bitIndex)
{
    switch (bitIndex) {
        case 0: return 24;  // cartesian
        case 1: return 24;  // spherical
        case 2: return 8;   // timestamp
        case 3: return 8;   // intensity
        case 4: return 12;  // normals
        case 5: return 8;   // row/col
        case 6: return 6;   // colour
        case 7: return 2;   // scan index
        case 8: return 2;   // returns
        case 9: return 5;   // invalid flags
        default: return 0;
    }
}

inline const char* oocE57FieldName(uint32_t bitIndex)
{
    switch (bitIndex) {
        case 0: return "cartesian";
        case 1: return "spherical";
        case 2: return "timeStamp";
        case 3: return "intensity";
        case 4: return "normals";
        case 5: return "rowColumn";
        case 6: return "colorRgb16";
        case 7: return "scanIndex";
        case 8: return "returns";
        case 9: return "invalidFlags";
        default: return "?";
    }
}

// Byte offset of a field inside the packed record, or -1 when the mask says it
// is absent. Offsets are a prefix sum over present fields in bit order, so
// adding a field to the mask shifts everything after it — which is exactly why
// the mask is stored in the header and the layout is never assumed.
inline int oocE57FieldOffset(uint32_t mask, OocE57Field field)
{
    if (!(mask & field)) return -1;
    int off = 0;
    for (uint32_t b = 0; b < E57F_Count; ++b) {
        const uint32_t bit = 1u << b;
        if (bit == static_cast<uint32_t>(field)) return off;
        if (mask & bit) off += static_cast<int>(oocE57FieldSize(b));
    }
    return -1;
}

// Packed record size for a mask, rounded up to 8 so that a record boundary
// never breaks the alignment of the doubles at its front.
inline uint32_t oocE57RecordSize(uint32_t mask)
{
    uint32_t sz = 0;
    for (uint32_t b = 0; b < E57F_Count; ++b)
        if (mask & (1u << b)) sz += oocE57FieldSize(b);
    return (sz + 7u) & ~7u;
}

// ── Attribute flags (OocHeader::attrFlags) ───────────────────────────────────
enum OocAttrFlag : uint32_t {
    // A uint64 source index is appended to every attribute record, giving each
    // point its position in the source file. Without it an export is faithful
    // in content but not in record order; with it the round trip is exact.
    // Off by default: 8 B/point is 8 GB on a billion-point cloud, and most
    // consumers never depend on order.
    OocAttr_SourceIndex = 1u << 0,

    // Multi-source files: node attribute blocks are per-source runs of
    // variable-size records (see "Multi-source files" above).
    OocAttr_SourceRuns  = 1u << 1,
};

// ── On-disk headers ──────────────────────────────────────────────────────────
//   Three layouts have existed. They share the first 40 bytes but differ in
//   total SIZE, and the node table starts immediately after the header, so a
//   reader must size the header by version before seeking past it. Point
//   payload offsets are absolute and stored per node, so they never move.

struct OocHeaderV1 {
    uint32_t magic;
    uint32_t version;
    uint64_t totalPoints;
    float    globalBmin[3];
    float    globalBmax[3];
    uint32_t nodeCount;
    uint32_t pad;
};
static_assert(sizeof(OocHeaderV1) == 48, "v1 header layout is frozen on disk");

struct OocHeaderV2 {
    uint32_t magic;
    uint32_t version;
    uint64_t totalPoints;
    float    globalBmin[3];
    float    globalBmax[3];
    uint32_t nodeCount;
    uint32_t internalMax;
    uint32_t leafMax;
    uint32_t maxLevel;
    uint32_t reserved[2];
};
static_assert(sizeof(OocHeaderV2) == 64, "v2 header layout is frozen on disk");

// v3 — the current layout. The first 64 bytes are byte-identical to v2, so a
// v2-era hex dump reading still lines up; everything new is appended.
struct OocHeader {
    // ── v2-compatible prefix (bytes 0..63) ───────────────────────────────────
    uint32_t magic;
    uint32_t version;
    uint64_t totalPoints;
    float    globalBmin[3];      // LOCAL coordinates (world = local + origin)
    float    globalBmax[3];
    uint32_t nodeCount;
    uint32_t internalMax;
    uint32_t leafMax;
    uint32_t maxLevel;
    uint32_t reservedV2[2];

    // ── v3 additions (bytes 64..255) ─────────────────────────────────────────
    //
    //   origin — the shift the importer subtracted before casting coordinates
    //   to float32. v1/v2 computed it, used it and threw it away, which is why
    //   an old .ooc cannot say where on Earth it is: its coordinates are
    //   metres from an unrecorded point. Recording it is what makes the render
    //   payload georeferenced rather than merely relative.
    double   originX, originY, originZ;

    uint64_t attrTableOffset;    // NodeAttrDesc[nodeCount]; 0 when no attributes
    uint64_t attrBytesTotal;     // total size of the attribute payload
    uint64_t blobDirOffset;      // OocBlobEntry[blobCount]; 0 when no blobs
    uint32_t blobCount;

    uint32_t attrSchema;         // OocAttrSchema
    uint32_t attrStride;         // bytes per attribute record, INCLUDING the
                                 // trailing source index when attrFlags says so
    uint32_t attrFlags;          // OocAttrFlag bitmask
    uint32_t canonFieldMask;     // OocE57Field bitmask (CanonicalE57 only)
    uint32_t sourceFormat;       // OocSourceFormat the file was imported from
    uint32_t sourcePointRecLen;  // LAS point record length (RawLas only)
    uint32_t sourcePointFormat;  // LAS point data record format (RawLas only)
    uint32_t sourceCount;        // multi-source files: number of sources; 0 otherwise
                                 // (was reservedV3[0], always written as 0)

    uint32_t reservedV3[27];     // zero-filled; pads the header to 256 B
};
static_assert(sizeof(OocHeader) == 256, "v3 header must stay 256 B (see reservedV3[])");

// Size of the header a given version stores on disk — i.e. where the node
// table begins. Returns 0 for a version this build does not know.
inline uint64_t oocHeaderSizeForVersion(uint32_t version)
{
    switch (version) {
        case OOC_VERSION_V1: return sizeof(OocHeaderV1);
        case OOC_VERSION_V2: return sizeof(OocHeaderV2);
        case OOC_VERSION:    return sizeof(OocHeader);
        default:             return 0;
    }
}

// ── OocSourceInfo — everything the builder needs to make the file lossless ───
//
//   Produced by CloudReader::probeSource() from the source file's own metadata,
//   consumed by OocCloud::build()/buildStreaming(). It is deliberately a plain
//   description rather than a live handle: the streaming builder runs for
//   minutes across many threads, and nothing in it should be able to reach back
//   into an open reader.
struct OocSourceInfo {
    OocSourceFormat format = OocSourceFormat::Unknown;
    OocAttrSchema   schema = OocAttrSchema::None;

    // Per-point attribute bytes as produced by the reader, WITHOUT the optional
    // source index. attrRecordStride() adds it back.
    uint32_t attrStride     = 0;
    uint32_t canonFieldMask = 0;     // CanonicalE57 only
    uint32_t lasRecordLen   = 0;     // RawLas only
    uint32_t lasPointFormat = 0;     // RawLas only

    // Requested by the caller (UI checkbox), not by the source file.
    bool     storeSourceIndex = false;

    // World = local + origin. Filled even when no attributes are stored.
    double   origin[3] = {0.0, 0.0, 0.0};

    QString  crsWkt;                 // empty when the source carries no CRS
    std::vector<OocBlob> blobs;      // verbatim source metadata

    uint32_t attrRecordStride() const {
        if (schema == OocAttrSchema::None) return 0;
        return attrStride + (storeSourceIndex ? 8u : 0u);
    }
    bool hasAttributes() const { return attrRecordStride() != 0; }
};
