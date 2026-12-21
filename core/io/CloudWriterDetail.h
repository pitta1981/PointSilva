#pragma once
// ─────────────────────────────────────────────────────────────────────────────
//  CloudWriterDetail — the pieces of CloudWriter that SourceExport reuses
// ─────────────────────────────────────────────────────────────────────────────
//
//   Not a public API: the record iteration, the archived-header patching, the
//   LAS/LAZ and E57 writers of CloudWriter.cpp, exposed so that the source
//   export (SourceExport.cpp) writes through the same code instead of a copy.

#include "CloudWriter.h"
#include "OocCloud.h"
#include <QByteArray>
#include <QString>
#include <cstdint>
#include <cstring>
#include <functional>

#ifdef HAVE_E57
namespace e57 { class Writer; struct RigidBodyTransform; }
#endif

namespace cwd {

// ── LAS public-header field offsets ──────────────────────────────────────────
namespace LasOff {
    constexpr int GlobalEncoding  = 6;    // uint16
    constexpr int VersionMinor    = 25;   // uint8
    constexpr int SystemId        = 26;   // char[32]
    constexpr int Software        = 58;   // char[32]
    constexpr int CreationDay     = 90;   // uint16
    constexpr int CreationYear    = 92;   // uint16
    constexpr int HeaderSize      = 94;   // uint16
    constexpr int OffsetToPoints  = 96;   // uint32
    constexpr int NumVlrs         = 100;  // uint32
    constexpr int PointFormatId   = 104;  // uint8
    constexpr int PointRecordLen  = 105;  // uint16
    constexpr int LegacyPtCount   = 107;  // uint32
    constexpr int LegacyPtByRet   = 111;  // uint32 × 5
    constexpr int ScaleX          = 131;  // double × 3
    constexpr int OffsetX         = 155;  // double × 3
    constexpr int MaxX            = 179;  // double, then minX, maxY, minY, maxZ, minZ
    constexpr int EvlrOffset      = 235;  // uint64   (1.4)
    constexpr int NumEvlrs        = 243;  // uint32   (1.4)
    constexpr int PtCount14       = 247;  // uint64   (1.4)
    constexpr int PtByRet14       = 255;  // uint64 × 15 (1.4)
}

template <typename T>
T peek(const QByteArray& b, int off, T dflt = T{})
{
    if (off < 0 || off + static_cast<int>(sizeof(T)) > b.size()) return dflt;
    T v{};
    std::memcpy(&v, b.constData() + off, sizeof(T));
    return v;
}

template <typename T>
void poke(QByteArray& b, int off, T v)
{
    if (off < 0 || off + static_cast<int>(sizeof(T)) > b.size()) return;
    std::memcpy(b.data() + off, &v, sizeof(T));
}

// VLR (54-byte header) or EVLR (60-byte header) region, filtered by `keep`;
// accepted records are copied byte for byte.
QByteArray filterVlrRegion(const QByteArray& region, bool extended, uint32_t& countOut,
                           const std::function<bool(const char*, uint16_t)>& keep);

// A projection record (GeoTIFF keys, OGC WKT): the ones a change of
// coordinate system replaces.
bool isProjectionVlr(const char* userId, uint16_t recordId);

// One OGC coordinate-system WKT VLR (LASF_Projection 2112).
QByteArray wktVlr(const QString& wkt);

// ── The records of one source ────────────────────────────────────────────────
// Where forEachSourceRecord is: the node and the point index within it of the
// record it is handing out (what the point mask is indexed by).
struct RecordPos { int node = -1; uint32_t index = 0; };

struct ExportSource {
    const OocCloud* cloud     = nullptr;
    mutable RecordPos pos;            // set by forEachSourceRecord before each record
    int             id        = -1;   // -1: the whole single-source file
    OocAttrSchema   schema    = OocAttrSchema::None;
    uint32_t        recOffset = 0;    // the source record's offset in a stored record
    uint32_t        stride    = 0;    // bytes from recOffset to the stored record's end
    int             srcIdxOff = -1;   // source index, relative to recOffset; -1 = absent
    uint32_t        lasRecLen = 0;
    uint32_t        lasFmt    = 0;
    uint32_t        canonMask = 0;
    uint64_t        nPoints   = 0;

    QByteArray blob(uint32_t tag, int sub = -1) const {
        return id < 0 ? cloud->blob(tag, sub) : cloud->sourceBlob(id, tag, sub);
    }
    QString crsWkt() const { return id < 0 ? cloud->crsWkt() : cloud->sourceCrsWkt(id); }
    bool hasSourceIndex() const { return srcIdxOff >= 0; }
};

// schema stays None when there is nothing exportable under that id.
ExportSource exportSource(const OocCloud& cloud, int sourceId);

// Every record of the source (its own record: s.stride bytes, index
// included), one node at a time. fn → false aborts.
bool forEachSourceRecord(const ExportSource& s,
                         const std::function<bool(const uint8_t*)>& fn,
                         const std::function<void(int)>& progress);

// ── Rigid transformations ────────────────────────────────────────────────────
//   Row-major 4×4, y = R·x + t.
void applyRigid(const double m[16], const double in[3], double out[3]);

#ifdef HAVE_E57
// pose ← T ∘ pose (T applied after the scan's own pose).
void composePose(const double m[16], e57::RigidBodyTransform& pose);
#endif

// ── Writers ──────────────────────────────────────────────────────────────────
bool writeLasUncompressed(const ExportSource& src, const QString& outPath,
                          const ExportOptions& opts, QString* error);
bool recompressToLaz(const QString& lasPath, const QString& lazPath,
                     const ExportOptions& opts, QString* error);

#ifdef HAVE_E57
// The scans of a canonical-E57 source, appended to an open writer (poses
// moved by opts' transform), and its images. Progress from `lo` to `hi`.
bool writeE57Scans(e57::Writer& writer, const ExportSource& src, const ExportOptions& opts,
                   int lo, int hi, QString* error);
void writeE57Images(e57::Writer& writer, const ExportSource& src, const ExportOptions& opts);
#endif

} // namespace cwd
