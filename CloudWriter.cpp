#include "CloudWriter.h"
#include "CloudWriterDetail.h"
#include "E57Metadata.h"
#include "PointMask.h"
#include <QFile>
#include <QFileInfo>
#include <QTemporaryDir>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QDebug>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <vector>

#ifdef HAVE_COPC
#  include <lazperf/writers.hpp>
#  include <lazperf/header.hpp>
#endif

#ifdef HAVE_E57
#  include <E57SimpleWriter.h>
#endif

// ─────────────────────────────────────────────────────────────────────────────
//  LAS public-header field offsets
// ─────────────────────────────────────────────────────────────────────────────
//
//   The header is patched in place inside the archived byte blob rather than
//   parsed into a struct and re-serialised. That is deliberate: the blob may be
//   a 1.2 header (227 B), a 1.4 one (375 B), or a longer one from a writer that
//   extended it, and only the handful of fields listed here are allowed to
//   change on export. Round-tripping through a struct would silently normalise
//   everything else to whatever this code happens to know about.

namespace cwd {

// ── VLR walking ──────────────────────────────────────────────────────────────
//   A VLR is a 54-byte header plus payload; an EVLR is the same with a 64-bit
//   length, so 60 bytes. `keep` decides which records survive; everything it
//   accepts is copied byte for byte and never interpreted, which is what lets
//   projection records, classification lookups and vendor blocks round-trip
//   through code that has no idea what they mean.
QByteArray filterVlrRegion(const QByteArray& region, bool extended, uint32_t& countOut,
                           const std::function<bool(const char*, uint16_t)>& keep)
{
    constexpr int kVlrHeaderLen  = 54;
    constexpr int kEvlrHeaderLen = 60;
    const int hdrLen = extended ? kEvlrHeaderLen : kVlrHeaderLen;

    QByteArray out;
    countOut = 0;
    int pos = 0;

    while (pos + hdrLen <= region.size()) {
        const char* p = region.constData() + pos;

        char userId[17] = {};
        std::memcpy(userId, p + 2, 16);
        uint16_t recordId = 0;
        std::memcpy(&recordId, p + 18, 2);

        uint64_t payloadLen = 0;
        if (extended) std::memcpy(&payloadLen, p + 20, 8);
        else { uint16_t l16 = 0; std::memcpy(&l16, p + 20, 2); payloadLen = l16; }

        const int payloadAt = pos + hdrLen;
        if (payloadLen > static_cast<uint64_t>(region.size() - payloadAt)) break;   // truncated

        if (keep(userId, recordId)) {
            out.append(region.constData() + pos, hdrLen + static_cast<int>(payloadLen));
            ++countOut;
        }
        pos = payloadAt + static_cast<int>(payloadLen);
    }
    return out;
}

bool isLaszipVlr(const char* userId, uint16_t recordId)
{
    return std::strcmp(userId, "laszip encoded") == 0 && recordId == 22204;
}

bool isExtraBytesVlr(const char* userId, uint16_t recordId)
{
    return std::strcmp(userId, "LASF_Spec") == 0 && recordId == 4;
}

// Drops the laszip VLR. That record describes the compression of the file it
// came from; carrying it into a differently compressed (or uncompressed) output
// would leave a header that lies about its own contents.
QByteArray filterVlrs(const QByteArray& region, bool extended, uint32_t& countOut)
{
    return filterVlrRegion(region, extended, countOut,
                           [](const char* u, uint16_t r) { return !isLaszipVlr(u, r); });
}

bool vlrRegionHasExtraBytes(const QByteArray& region)
{
    uint32_t n = 0;
    filterVlrRegion(region, false, n,
                    [](const char* u, uint16_t r) { return isExtraBytesVlr(u, r); });
    return n > 0;
}

// ── LAS return-number extraction ─────────────────────────────────────────────
//   Byte 14 of every point record holds the return fields, but the split moved
//   in LAS 1.4: formats 0-5 pack return number into 3 bits, formats 6-10 use 4.
//   The by-return histogram in the header has to be recomputed on export (the
//   archived one describes the source file, which an export need not equal), so
//   the split matters.
int lasReturnNumber(const uint8_t* rec, uint32_t pointFormat)
{
    if (pointFormat <= 5) return rec[14] & 0x07;
    return rec[14] & 0x0F;      // formats 6-10: 4-bit return number
}

// A point's scaled coordinates, for recomputing the header bounding box.
void lasCoords(const uint8_t* rec, const double scale[3], const double off[3], double out[3])
{
    int32_t raw[3];
    std::memcpy(raw, rec, 12);
    for (int k = 0; k < 3; ++k) out[k] = raw[k] * scale[k] + off[k];
}

// ── Node iteration ───────────────────────────────────────────────────────────
//   Walks every node's attribute block, handing the caller one record at a
//   time. Nothing accumulates: one node's attributes at a time, which is
//   bounded by leafMax × stride.
//
//   fn(record) → false aborts. `onlySource` ≥ 0 (multi-source files) visits
//   only that source's run of each node and skips the others' bytes.
bool forEachAttrRecord(const OocCloud& cloud,
                       const std::function<bool(const uint8_t*)>& fn,
                       const std::function<void(int)>& progress,
                       int onlySource = -1, RecordPos* pos = nullptr)
{
    const int nodes = cloud.nodeCount();
    std::vector<uint8_t> buf;
    int lastPct = -1;

    for (int n = 0; n < nodes; ++n) {
        const uint32_t count = cloud.nodeDataCount(n);
        if (count == 0) continue;

        const uint8_t* block = cloud.nodeAttrView(n);
        if (!block) {
            if (!cloud.loadNodeAttr(n, buf) || buf.empty()) return false;
            block = buf.data();
        }
        const OocAttrRecords recs = cloud.attrRecords(n, block);
        if (!recs.valid()) return false;

        if (recs.stride()) {
            for (uint32_t i = 0; i < count; ++i) {
                if (pos) { pos->node = n; pos->index = i; }
                if (!fn(recs[i])) return false;
            }
        } else {
            for (const OocAttrRecords::Run& r : recs.runs()) {
                if (onlySource >= 0 && r.source != onlySource) continue;
                for (uint32_t i = 0; i < r.end - r.first; ++i) {
                    if (pos) { pos->node = n; pos->index = r.first + i; }
                    if (!fn(block + r.offset + static_cast<size_t>(i) * r.stride)) return false;
                }
            }
        }

        if (progress) {
            const int pct = static_cast<int>((static_cast<int64_t>(n) + 1) * 100 / nodes);
            if (pct != lastPct) { progress(pct); lastPct = pct; }
        }
    }
    return true;
}

// ── ExportSource ─────────────────────────────────────────────────────────────
//   What the exporters need to know about the records they write back: their
//   layout, how many there are, and where the source's own metadata blobs
//   are. For an ordinary file that is the file itself; for a multi-source
//   file it is ONE of its sources, whose record sits behind the Multi header
//   of each stored record (see OocFormat.h). Keeping the exporters on this
//   view rather than on the cloud is what lets one LAS writer and one E57
//   writer serve both cases.
// schema stays None when there is nothing exportable under that id.
ExportSource exportSource(const OocCloud& cloud, int sourceId)
{
    ExportSource s;
    s.cloud = &cloud;
    if (!cloud.hasAttributes()) return s;

    if (cloud.attrSchema() != OocAttrSchema::Multi) {
        if (sourceId > 0) return s;
        s.schema    = cloud.attrSchema();
        s.stride    = cloud.attrStride();
        s.srcIdxOff = cloud.sourceIndexOffset();
        s.lasRecLen = cloud.lasRecordLen();
        s.lasFmt    = cloud.lasPointFormat();
        s.canonMask = cloud.canonFieldMask();
        s.nPoints   = cloud.totalPoints();
        return s;
    }

    const OocSourceDesc* d = cloud.source(sourceId);
    if (!d) return s;
    s.id        = sourceId;
    s.schema    = d->schema;
    s.recOffset = kOocMultiRecordHeader;
    s.stride    = d->recordStride - kOocMultiRecordHeader;
    s.srcIdxOff = d->hasSourceIndex ? static_cast<int>(s.stride) - 8 : -1;
    s.lasRecLen = d->lasRecordLen;
    s.lasFmt    = d->lasPointFormat;
    s.canonMask = d->canonFieldMask;
    s.nPoints   = d->pointCount;
    return s;
}

// forEachAttrRecord restricted to one source: the callback sees the
// source's own record (s.stride bytes, index included), nothing else.
bool forEachSourceRecord(const ExportSource& s,
                         const std::function<bool(const uint8_t*)>& fn,
                         const std::function<void(int)>& progress)
{
    if (s.id < 0) return forEachAttrRecord(*s.cloud, fn, progress, -1, &s.pos);
    return forEachAttrRecord(*s.cloud, [&](const uint8_t* rec) -> bool {
        if (OocCloud::recordSourceId(rec) != s.id) return false;   // run table lied
        return fn(rec + s.recOffset);
    }, progress, s.id, &s.pos);
}

// ── Coordinate systems in LAS ────────────────────────────────────────────────
bool isProjectionVlr(const char* userId, uint16_t recordId)
{
    return std::strcmp(userId, "LASF_Projection") == 0
        && (recordId == 34735 || recordId == 34736 || recordId == 34737
            || recordId == 2111 || recordId == 2112);
}

QByteArray wktVlr(const QString& wkt)
{
    QByteArray payload = wkt.toUtf8();
    payload.append('\0');
    QByteArray v(54, '\0');
    std::memcpy(v.data() + 2, "LASF_Projection", 15);
    poke<uint16_t>(v, 18, 2112);
    poke<uint16_t>(v, 20, static_cast<uint16_t>(std::min<int>(payload.size(), 65535)));
    std::memcpy(v.data() + 22, "OGC coordinate system WKT", 25);
    v.append(payload.left(65535));
    return v;
}

// ── Rigid transformations ────────────────────────────────────────────────────
void applyRigid(const double m[16], const double in[3], double out[3])
{
    for (int r = 0; r < 3; ++r)
        out[r] = m[4 * r] * in[0] + m[4 * r + 1] * in[1] + m[4 * r + 2] * in[2] + m[4 * r + 3];
}

#ifdef HAVE_E57
void composePose(const double m[16], e57::RigidBodyTransform& pose)
{
    // Pose rotation as a matrix (unit quaternion w, x, y, z).
    const double w = pose.rotation.w, x = pose.rotation.x, y = pose.rotation.y, z = pose.rotation.z;
    const double P[3][3] = {
        {1 - 2 * (y * y + z * z), 2 * (x * y - w * z),     2 * (x * z + w * y)},
        {2 * (x * y + w * z),     1 - 2 * (x * x + z * z), 2 * (y * z - w * x)},
        {2 * (x * z - w * y),     2 * (y * z + w * x),     1 - 2 * (x * x + y * y)}};
    double R[3][3];
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            R[i][j] = m[4 * i] * P[0][j] + m[4 * i + 1] * P[1][j] + m[4 * i + 2] * P[2][j];
    const double t[3] = {pose.translation.x, pose.translation.y, pose.translation.z};
    double t2[3];
    applyRigid(m, t, t2);
    pose.translation.x = t2[0]; pose.translation.y = t2[1]; pose.translation.z = t2[2];
    // Back to a quaternion (Shepperd), normalised.
    double qw, qx, qy, qz;
    const double tr = R[0][0] + R[1][1] + R[2][2];
    if (tr > 0) {
        const double sq = std::sqrt(tr + 1.0) * 2;
        qw = 0.25 * sq; qx = (R[2][1] - R[1][2]) / sq; qy = (R[0][2] - R[2][0]) / sq; qz = (R[1][0] - R[0][1]) / sq;
    } else if (R[0][0] > R[1][1] && R[0][0] > R[2][2]) {
        const double sq = std::sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2;
        qw = (R[2][1] - R[1][2]) / sq; qx = 0.25 * sq; qy = (R[0][1] + R[1][0]) / sq; qz = (R[0][2] + R[2][0]) / sq;
    } else if (R[1][1] > R[2][2]) {
        const double sq = std::sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2;
        qw = (R[0][2] - R[2][0]) / sq; qx = (R[0][1] + R[1][0]) / sq; qy = 0.25 * sq; qz = (R[1][2] + R[2][1]) / sq;
    } else {
        const double sq = std::sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2;
        qw = (R[1][0] - R[0][1]) / sq; qx = (R[0][2] + R[2][0]) / sq; qy = (R[1][2] + R[2][1]) / sq; qz = 0.25 * sq;
    }
    if (qw < 0) { qw = -qw; qx = -qx; qy = -qy; qz = -qz; }
    const double n = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
    pose.rotation.w = qw / n; pose.rotation.x = qx / n; pose.rotation.y = qy / n; pose.rotation.z = qz / n;
}
#endif

} // namespace cwd

// ── PointRule ────────────────────────────────────────────────────────────────
bool PointRule::writesClass() const
{
    if (!mask) return false;
    for (int16_t c : classOf) if (c >= 0) return true;
    return false;
}

PointRule::Decision PointRule::decide(int node, uint32_t index) const
{
    Decision d;
    if (!mask) return d;
    const uint8_t* fl = mask->nodeFlags(node);
    if (!fl) return d;
    const uint8_t f = fl[index];
    if ((f & kFlagHidden) && !includeHidden) { d.keep = false; return d; }
    if (f & kFlagHasLabel) d.cls = classOf[flagLabelId(f)];
    return d;
}

using namespace cwd;

// ─────────────────────────────────────────────────────────────────────────────
//  Capability queries
// ─────────────────────────────────────────────────────────────────────────────

bool CloudWriter::canExportLas(const OocCloud& cloud, int sourceId)
{
    const ExportSource s = exportSource(cloud, sourceId);
    return s.schema == OocAttrSchema::RawLas
        && !s.blob(OocBlobTag::LasHeader).isEmpty()
        && s.lasRecLen > 0;
}

bool CloudWriter::canExportE57(const OocCloud& cloud, int sourceId)
{
#ifndef HAVE_E57
    (void)cloud; (void)sourceId;
    return false;
#else
    const ExportSource s = exportSource(cloud, sourceId);
    return s.schema == OocAttrSchema::CanonicalE57
        && !s.blob(OocBlobTag::E57Scans).isEmpty()
        && (s.canonMask & (E57F_Cartesian | E57F_Spherical)) != 0;
#endif
}

QString CloudWriter::describeExportability(const OocCloud& cloud, int sourceId)
{
    if (cloud.attrSchema() == OocAttrSchema::Multi) {
        if (!cloud.isMultiSource())
            return QObject::tr("This merged file has no usable source list, so its "
                               "sources cannot be told apart for export.");
        const OocSourceDesc* d = cloud.source(sourceId);
        if (!d)
            return QObject::tr("This file merges %1 sources. Each one can be exported "
                               "back to its own format; choose which.")
                       .arg(cloud.sourceCount());
        const QString order = d->hasSourceIndex
            ? QObject::tr("in its original point order")
            : QObject::tr("point order will differ (merged without source indices)");
        if (canExportLas(cloud, sourceId))
            return QObject::tr("%1 → LAS/LAZ: every field and its own header preserved, %2.")
                       .arg(d->file, order);
        if (canExportE57(cloud, sourceId))
            return QObject::tr("%1 → E57: scans, poses, images and stored point fields, %2.")
                       .arg(d->file, order);
        return QObject::tr("%1 was merged geometry-only and cannot be written back to "
                           "its original format.").arg(d->file);
    }

    if (!cloud.hasAttributes()) {
        return QObject::tr(
            "This file stores geometry and colour only — it was imported before "
            "OOC1 v3, or from a source this build could not read losslessly. "
            "Re-import the original to enable export.");
    }
    if (canExportLas(cloud, sourceId)) {
        return cloud.hasSourceIndex()
            ? QObject::tr("LAS/LAZ export: exact, including original record order.")
            : QObject::tr("LAS/LAZ export: every field preserved, but record order "
                          "will differ (the file was imported without a source index).");
    }
    if (canExportE57(cloud, sourceId)) {
        return cloud.hasSourceIndex()
            ? QObject::tr("E57 export: scans, poses, images and all stored point "
                          "fields, in the original point order.")
            : QObject::tr("E57 export: scans, poses, images and all stored point "
                          "fields; point order within a scan will differ.");
    }
    return QObject::tr("This file carries per-point attributes but no source header, "
                       "so it cannot be written back to its original format.");
}

bool CloudWriter::exportTo(const OocCloud& cloud, const QString& outPath,
                           const ExportOptions& opts, QString* error)
{
    const QString ext = QFileInfo(outPath).suffix().toLower();
    if (ext == "las") return exportLas(cloud, outPath, opts, error);
    if (ext == "laz") {
        ExportOptions o = opts;
        o.compress = true;
        return exportLas(cloud, outPath, o, error);
    }
    if (ext == "e57") return exportE57(cloud, outPath, opts, error);
    if (error) *error = QObject::tr("Unsupported export format: .%1").arg(ext);
    return false;
}

// ─────────────────────────────────────────────────────────────────────────────
//  LAS / LAZ export
// ─────────────────────────────────────────────────────────────────────────────
//
//   Order restoration uses scattered writes rather than a sort. The natural
//   approach — collect (sourceIndex, record) pairs, sort, write sequentially —
//   needs the whole index in RAM: 16 GB for a billion points, on an export
//   whose entire point is to handle files that did not fit in RAM to begin
//   with. Pre-sizing the output and writing each record straight to
//   offsetToPoints + sourceIndex × recordLength needs no index at all and no
//   memory beyond one node, at the cost of a random write pattern the page
//   cache absorbs well.

bool cwd::writeLasUncompressed(const ExportSource& src, const QString& outPath,
                               const ExportOptions& opts, QString* error)
{
    const uint32_t recLen  = src.lasRecLen;
    const uint32_t fmt     = src.lasFmt;
    const uint64_t nPoints = src.nPoints;

    QByteArray header = src.blob(OocBlobTag::LasHeader);
    if (header.size() < 227) {
        if (error) *error = QObject::tr("Archived LAS header is too short (%1 B)").arg(header.size());
        return false;
    }

    // ── VLR / EVLR regions ───────────────────────────────────────────────────
    uint32_t vlrCount = 0, evlrCount = 0;
    QByteArray vlrs  = filterVlrs(src.blob(OocBlobTag::LasVlrs),  false, vlrCount);
    QByteArray evlrs = filterVlrs(src.blob(OocBlobTag::LasEvlrs), true,  evlrCount);

    // A new coordinate system replaces every projection record (GeoTIFF
    // keys, WKT) with one WKT record — or with none when it is unknown.
    if (opts.replaceCrs) {
        const auto notProj = [](const char* u, uint16_t r) { return !isProjectionVlr(u, r); };
        vlrs  = filterVlrRegion(vlrs,  false, vlrCount,  notProj);
        evlrs = filterVlrRegion(evlrs, true,  evlrCount, notProj);
        if (!opts.crsWkt.isEmpty()) {
            vlrs.append(wktVlr(opts.crsWkt));
            ++vlrCount;
        }
        // The WKT bit: set when a WKT record is written — and always for point
        // formats 6-10, for which LAS 1.4 allows no other CRS encoding.
        if (peek<uint8_t>(header, LasOff::VersionMinor, 2) >= 4) {
            uint16_t ge = peek<uint16_t>(header, LasOff::GlobalEncoding);
            const bool wkt = !opts.crsWkt.isEmpty() || (fmt & 0x3F) >= 6;
            ge = wkt ? static_cast<uint16_t>(ge | 0x10u) : static_cast<uint16_t>(ge & ~0x10u);
            poke<uint16_t>(header, LasOff::GlobalEncoding, ge);
        }
    }

    const uint16_t headerSize    = peek<uint16_t>(header, LasOff::HeaderSize,
                                                  static_cast<uint16_t>(header.size()));
    const uint64_t pointsAt      = static_cast<uint64_t>(headerSize) + static_cast<uint64_t>(vlrs.size());
    const uint64_t pointBytes    = nPoints * recLen;
    const uint64_t evlrAt        = pointsAt + pointBytes;

    // ── Order strategy ───────────────────────────────────────────────────────
    const int  srcIdxOff   = src.srcIdxOff;
    const PointRule* rule = opts.rule && opts.rule->active() ? opts.rule : nullptr;
    const bool dropping = rule && rule->filters();
    // Points left out make the stored index point past the end of what is written.
    const bool restoreOrder = opts.preserveOrder && srcIdxOff >= 0 && !dropping;
    if (opts.preserveOrder && srcIdxOff < 0)
        qWarning() << "exportLas: no source index stored — writing in octree order";

    // ── Open and pre-size ────────────────────────────────────────────────────
    std::fstream f(outPath.toStdString(),
                   std::ios::binary | std::ios::out | std::ios::trunc);
    if (!f) {
        if (error) *error = QObject::tr("Cannot create %1").arg(outPath);
        return false;
    }
    // Reserving the full extent up front is what makes the scattered path
    // legal: every record lands inside a region that already exists.
    f.seekp(static_cast<std::streamoff>(evlrAt + static_cast<uint64_t>(evlrs.size()) - 1));
    f.put('\0');
    if (!f) {
        if (error) *error = QObject::tr("Cannot pre-size %1 (out of disk space?)").arg(outPath);
        return false;
    }

    // ── Scale/offset, for the recomputed bounding box ────────────────────────
    double scale[3], offs[3];
    for (int k = 0; k < 3; ++k) {
        scale[k] = peek<double>(header, LasOff::ScaleX  + 8 * k, 1.0);
        offs[k]  = peek<double>(header, LasOff::OffsetX + 8 * k, 0.0);
    }

    // ── A rigid transformation: X/Y/Z requantised ────────────────────────────
    //   Each record's coordinates are moved in double and stored again at the
    //   file's own scale, under an offset moved with the data (rounded to a
    //   multiple of the scale), so the error is at most half a scale step —
    //   the precision the file declares anyway. Every other byte is kept.
    double offsOut[3] = { offs[0], offs[1], offs[2] };
    if (opts.hasTransform) {
        double o2[3];
        applyRigid(opts.transform, offs, o2);
        for (int k = 0; k < 3; ++k) offsOut[k] = std::round(o2[k] / scale[k]) * scale[k];
    }
    std::vector<uint8_t> moved(opts.hasTransform || (rule && rule->writesClass()) ? recLen : 0);
    bool coordOutOfRange = false;

    // ── Point records ────────────────────────────────────────────────────────
    //   The header's counts and bounding box describe the SOURCE file. They are
    //   recomputed from what is actually written, so that an export of a subset
    //   (a future filter, a cropped selection) produces a self-consistent file
    //   rather than one whose header contradicts its contents.
    uint64_t byReturn[16] = {};
    double   bmin[3] = { 1e308,  1e308,  1e308};
    double   bmax[3] = {-1e308, -1e308, -1e308};
    uint64_t written = 0;
    bool     outOfRange = false;

    const bool ok = forEachSourceRecord(src, [&](const uint8_t* rec) -> bool {
        PointRule::Decision dec;
        if (rule) {
            dec = rule->decide(src.pos.node, src.pos.index);
            if (!dec.keep) return true;
        }
        uint64_t slot = written;
        if (restoreOrder) {
            std::memcpy(&slot, rec + srcIdxOff, 8);
            if (slot >= nPoints) { outOfRange = true; return false; }
        }

        const uint8_t* out = rec;
        if (opts.hasTransform) {
            double w[3], w2[3];
            lasCoords(rec, scale, offs, w);
            applyRigid(opts.transform, w, w2);
            int32_t q[3];
            for (int k = 0; k < 3; ++k) {
                const double v = std::round((w2[k] - offsOut[k]) / scale[k]);
                if (!(v >= -2147483648.0 && v <= 2147483647.0)) { coordOutOfRange = true; return false; }
                q[k] = static_cast<int32_t>(v);
            }
            std::memcpy(moved.data(), rec, recLen);
            std::memcpy(moved.data(), q, 12);
            out = moved.data();
        }
        if (dec.cls >= 0) {   // a classification added in the viewer
            if (out != moved.data()) { std::memcpy(moved.data(), rec, recLen); out = moved.data(); }
            if ((fmt & 0x3F) <= 5) moved[15] = static_cast<uint8_t>((moved[15] & 0xE0) | (dec.cls & 31));
            else                   moved[16] = static_cast<uint8_t>(dec.cls);
        }

        f.seekp(static_cast<std::streamoff>(pointsAt + slot * recLen));
        f.write(reinterpret_cast<const char*>(out), recLen);
        if (!f) return false;

        double c[3];
        lasCoords(out, scale, offsOut, c);
        for (int k = 0; k < 3; ++k) {
            bmin[k] = std::min(bmin[k], c[k]);
            bmax[k] = std::max(bmax[k], c[k]);
        }
        const int rn = lasReturnNumber(rec, fmt);
        if (rn >= 1 && rn <= 15) ++byReturn[rn];

        ++written;
        return true;
    }, opts.progress);

    if (outOfRange) {
        if (error) *error = QObject::tr(
            "A stored source index is outside the file's point range — the "
            "attribute stream is inconsistent and the export was stopped.");
        return false;
    }
    if (coordOutOfRange) {
        if (error) *error = QObject::tr(
            "A transformed coordinate does not fit the LAS file's integer range at its "
            "scale; export to E57, or as a combined LAS (which chooses its own scale).");
        return false;
    }
    if (opts.hasTransform)
        for (int k = 0; k < 3; ++k) poke<double>(header, LasOff::OffsetX + 8 * k, offsOut[k]);
    if (!ok) {
        if (error) *error = QObject::tr("Failed while writing point records to %1").arg(outPath);
        return false;
    }
    if (written != nPoints) {
        // Not fatal — the header is written from the true count — but it means
        // the octree and the header disagree, which is worth surfacing.
        qWarning() << "exportLas: wrote" << written << "points, header declared" << nPoints;
    }

    // ── EVLRs ────────────────────────────────────────────────────────────────
    const uint64_t realEvlrAt = pointsAt + written * recLen;
    if (!evlrs.isEmpty()) {
        f.seekp(static_cast<std::streamoff>(realEvlrAt));
        f.write(evlrs.constData(), evlrs.size());
    }

    // ── Patch the header ─────────────────────────────────────────────────────
    poke<uint32_t>(header, LasOff::OffsetToPoints, static_cast<uint32_t>(pointsAt));
    poke<uint32_t>(header, LasOff::NumVlrs,        vlrCount);
    // Clear the compression bit: this output is uncompressed whatever the
    // source was. (A .laz is produced by recompressing this file afterwards,
    // and laz-perf writes its own header for it.)
    poke<uint8_t>(header, LasOff::PointFormatId, static_cast<uint8_t>(fmt & 0x3F));
    poke<uint16_t>(header, LasOff::PointRecordLen, static_cast<uint16_t>(recLen));

    const uint8_t minorVersion = peek<uint8_t>(header, LasOff::VersionMinor, 2);

    // Legacy 32-bit counts: only meaningful below 2^32, and LAS 1.4 requires
    // them to be zero for the point formats that postdate them.
    const bool legacyValid = (written <= 0xFFFFFFFFull) && (fmt <= 5);
    poke<uint32_t>(header, LasOff::LegacyPtCount,
                   legacyValid ? static_cast<uint32_t>(written) : 0u);
    for (int r = 0; r < 5; ++r)
        poke<uint32_t>(header, LasOff::LegacyPtByRet + 4 * r,
                       legacyValid ? static_cast<uint32_t>(byReturn[r + 1]) : 0u);

    if (minorVersion >= 4 && header.size() >= 375) {
        poke<uint64_t>(header, LasOff::PtCount14, written);
        for (int r = 0; r < 15; ++r)
            poke<uint64_t>(header, LasOff::PtByRet14 + 8 * r, byReturn[r + 1]);
        poke<uint32_t>(header, LasOff::NumEvlrs,   evlrs.isEmpty() ? 0u : evlrCount);
        poke<uint64_t>(header, LasOff::EvlrOffset, evlrs.isEmpty() ? 0ull : realEvlrAt);
    }

    if (written > 0) {
        const double box[6] = { bmax[0], bmin[0], bmax[1], bmin[1], bmax[2], bmin[2] };
        for (int k = 0; k < 6; ++k) poke<double>(header, LasOff::MaxX + 8 * k, box[k]);
    }

    f.seekp(0);
    f.write(header.constData(), headerSize);
    if (!vlrs.isEmpty()) f.write(vlrs.constData(), vlrs.size());

    // Truncate away the tail the pre-size reserved but a short write did not
    // fill, so the file ends exactly where its EVLRs do.
    f.flush();
    const bool good = static_cast<bool>(f);
    f.close();
    if (good) {
        QFile qf(outPath);
        const qint64 realEnd = static_cast<qint64>(realEvlrAt) + evlrs.size();
        if (qf.size() > realEnd && qf.open(QIODevice::ReadWrite)) {
            qf.resize(realEnd);
            qf.close();
        }
    }

    if (!good) {
        if (error) *error = QObject::tr("I/O error finalising %1").arg(outPath);
        return false;
    }

    qInfo() << "exportLas:" << written << "points →" << outPath
            << (restoreOrder ? "(original order)" : "(octree order)");
    return true;
}

// ── LAZ ──────────────────────────────────────────────────────────────────────
//   Compression is a second pass over the uncompressed file rather than being
//   fused into the write above. LAZ chunks are entropy-coded and strictly
//   sequential, which is incompatible with the scattered writes that restore
//   record order — so the two are separated, and each does the one thing it can
//   do correctly. The price is one temporary file the size of the raw LAS.

bool cwd::recompressToLaz(const QString& lasPath, const QString& lazPath,
                          const ExportOptions& opts, QString* error)
{
#ifndef HAVE_COPC
    (void)lasPath; (void)lazPath; (void)opts;
    if (error) *error = QObject::tr("LAZ export requires laz-perf "
                                    "(git submodule update --init --recursive)");
    return false;
#else
    QFile inFile(lasPath);
    if (!inFile.open(QIODevice::ReadOnly)) {
        if (error) *error = QObject::tr("Cannot reopen the intermediate LAS file");
        return false;
    }

    // The intermediate was written by writeLasUncompressed(), so its header,
    // VLRs and EVLRs are already the ones this export should ship. They are
    // re-read here rather than passed in, so that whatever that function
    // decided is what gets compressed — one source of truth.
    QByteArray head = inFile.read(375);
    if (head.size() < 227) {
        if (error) *error = QObject::tr("Intermediate LAS file is truncated");
        return false;
    }

    const uint16_t headerSize = peek<uint16_t>(head, LasOff::HeaderSize, 227);
    const uint32_t pointsAt   = peek<uint32_t>(head, LasOff::OffsetToPoints);
    const uint16_t recLen     = peek<uint16_t>(head, LasOff::PointRecordLen);
    const uint8_t  fmt        = peek<uint8_t>(head, LasOff::PointFormatId);
    const uint8_t  minorVer   = peek<uint8_t>(head, LasOff::VersionMinor, 2);
    // The 64-bit count exists only in a 1.4 header. On a 1.2 header (227 B) that
    // offset lands in the VLR region, so reading it unconditionally does not
    // return zero — it returns projection-record bytes reinterpreted as a point
    // count, and the compressor then walks off the end of the file.
    uint64_t nPoints = (minorVer >= 4 && headerSize >= 375)
        ? peek<uint64_t>(head, LasOff::PtCount14)
        : 0;
    if (nPoints == 0) nPoints = peek<uint32_t>(head, LasOff::LegacyPtCount);

    if (recLen == 0 || nPoints == 0 || pointsAt < headerSize) {
        if (error) *error = QObject::tr("Intermediate LAS file is malformed");
        return false;
    }

    head = head.left(headerSize);
    inFile.seek(headerSize);
    const QByteArray ourVlrs = inFile.read(static_cast<qint64>(pointsAt) - headerSize);
    const uint32_t ourVlrCount = peek<uint32_t>(head, LasOff::NumVlrs);

    inFile.seek(static_cast<qint64>(pointsAt) + static_cast<qint64>(nPoints) * recLen);
    const QByteArray ourEvlrs = inFile.readAll();

    // Extra bytes: whatever the record carries beyond the standard layout for
    // its format. laz-perf needs the count to build the right compressor.
    static const int stdLen[11] = {20, 28, 26, 34, 57, 63, 30, 36, 38, 59, 67};
    const int extraBytes = (fmt <= 10)
        ? std::max(0, static_cast<int>(recLen) - stdLen[fmt])
        : 0;

    // ── Compress the point records ───────────────────────────────────────────
    //   laz-perf writes a complete file of its own: it rewrites the header from
    //   its config at close() and emits only the VLRs it needs (laszip, and an
    //   Extra Bytes descriptor). That header knows nothing about the source's
    //   system identifier, generating software, creation date, projection VLRs
    //   or EVLRs — so its output is treated as a *point-data container* and the
    //   real header is spliced back on below. Compressing into the final path
    //   directly would silently drop the CRS.
    const QString stagedLaz = lazPath + ".staging";
    try {
        lazperf::writer::named_file::config cfg;
        cfg.scale.x  = peek<double>(head, LasOff::ScaleX,      1.0);
        cfg.scale.y  = peek<double>(head, LasOff::ScaleX  + 8, 1.0);
        cfg.scale.z  = peek<double>(head, LasOff::ScaleX  + 16, 1.0);
        cfg.offset.x = peek<double>(head, LasOff::OffsetX,      0.0);
        cfg.offset.y = peek<double>(head, LasOff::OffsetX + 8,  0.0);
        cfg.offset.z = peek<double>(head, LasOff::OffsetX + 16, 0.0);
        cfg.pdrf          = fmt & 0x3F;
        cfg.minor_version = minorVer;
        cfg.extra_bytes   = extraBytes;

        lazperf::writer::named_file out(stagedLaz.toStdString(), cfg);

        std::ifstream in(lasPath.toStdString(), std::ios::binary);
        in.seekg(pointsAt);
        std::vector<char> rec(recLen);
        for (uint64_t i = 0; i < nPoints; ++i) {
            in.read(rec.data(), recLen);
            if (in.gcount() != recLen) {
                if (error) *error = QObject::tr("Intermediate LAS file ended early");
                QFile::remove(stagedLaz);
                return false;
            }
            out.writePoint(rec.data());
            if (opts.progress && (i % 500000 == 0))
                opts.progress(static_cast<int>(i * 90 / nPoints));
        }
        out.close();
    } catch (const std::exception& ex) {
        if (error) *error = QObject::tr("LAZ compression failed: %1").arg(ex.what());
        QFile::remove(stagedLaz);
        return false;
    }
    inFile.close();

    // ── Splice the archived header back on ───────────────────────────────────
    QFile staged(stagedLaz);
    if (!staged.open(QIODevice::ReadOnly)) {
        if (error) *error = QObject::tr("Cannot reopen the compressed intermediate");
        return false;
    }
    QByteArray lazHead = staged.read(375);
    const uint16_t lazHeaderSize = peek<uint16_t>(lazHead, LasOff::HeaderSize, 227);
    const uint32_t lazPointsAt   = peek<uint32_t>(lazHead, LasOff::OffsetToPoints);
    const uint32_t lazVlrCount   = peek<uint32_t>(lazHead, LasOff::NumVlrs);

    staged.seek(lazHeaderSize);
    QByteArray lazVlrs = staged.read(static_cast<qint64>(lazPointsAt) - lazHeaderSize);
    uint32_t   lazKeptCount = lazVlrCount;

    // laz-perf synthesises an Extra Bytes descriptor when the record carries
    // extra bytes, naming the fields FIELD_0…FIELD_n because it has no idea
    // what they are. If the source file shipped its own — with the real names,
    // types and scales — keeping both would leave two contradictory
    // descriptions of the same bytes, and which one a reader believes is
    // anyone's guess. The source's wins.
    if (extraBytes > 0 && vlrRegionHasExtraBytes(ourVlrs)) {
        lazVlrs = filterVlrRegion(lazVlrs, false, lazKeptCount,
                                  [](const char* u, uint16_t r) { return !isExtraBytesVlr(u, r); });
    }

    // Everything from the point region on: an 8-byte chunk-table offset, the
    // compressed chunks, then the chunk table itself.
    staged.seek(lazPointsAt);
    QByteArray tail = staged.readAll();
    staged.close();
    QFile::remove(stagedLaz);

    if (tail.size() < 8) {
        if (error) *error = QObject::tr("Compressed intermediate is malformed");
        return false;
    }

    const uint64_t newPointsAt = static_cast<uint64_t>(headerSize)
                               + static_cast<uint64_t>(ourVlrs.size())
                               + static_cast<uint64_t>(lazVlrs.size());
    const int64_t  shift = static_cast<int64_t>(newPointsAt) - static_cast<int64_t>(lazPointsAt);

    // The first 8 bytes of the point region are an ABSOLUTE file offset to the
    // chunk table. Moving the point region without adjusting it leaves a file
    // that opens, reports the right point count, and then decompresses garbage.
    {
        uint64_t chunkTableAt = 0;
        std::memcpy(&chunkTableAt, tail.constData(), 8);
        chunkTableAt = static_cast<uint64_t>(static_cast<int64_t>(chunkTableAt) + shift);
        std::memcpy(tail.data(), &chunkTableAt, 8);
    }

    QByteArray outHead = head;
    poke<uint8_t>(outHead, LasOff::PointFormatId, static_cast<uint8_t>((fmt & 0x3F) | 0x80));
    poke<uint32_t>(outHead, LasOff::NumVlrs, ourVlrCount + lazKeptCount);
    poke<uint32_t>(outHead, LasOff::OffsetToPoints, static_cast<uint32_t>(newPointsAt));
    if (minorVer >= 4 && outHead.size() >= 375) {
        poke<uint64_t>(outHead, LasOff::EvlrOffset,
                       ourEvlrs.isEmpty() ? 0ull
                                          : newPointsAt + static_cast<uint64_t>(tail.size()));
    }

    QFile outFile(lazPath);
    if (!outFile.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
        if (error) *error = QObject::tr("Cannot create %1").arg(lazPath);
        return false;
    }
    outFile.write(outHead);
    outFile.write(ourVlrs);
    outFile.write(lazVlrs);
    outFile.write(tail);
    if (!ourEvlrs.isEmpty()) outFile.write(ourEvlrs);
    const bool ok = (outFile.error() == QFile::NoError);
    outFile.close();

    if (!ok) {
        if (error) *error = QObject::tr("I/O error writing %1").arg(lazPath);
        return false;
    }
    if (opts.progress) opts.progress(100);

    qInfo() << "recompressToLaz:" << nPoints << "points,"
            << ourVlrCount << "source VLR(s) +" << lazKeptCount << "laz VLR(s),"
            << ourEvlrs.size() << "B of EVLRs →" << lazPath;
    return true;
#endif
}

bool CloudWriter::exportLas(const OocCloud& cloud, const QString& outPath,
                            const ExportOptions& opts, QString* error)
{
    if (!canExportLas(cloud, opts.sourceId)) {
        if (error) *error = describeExportability(cloud, opts.sourceId);
        return false;
    }
    const ExportSource src = exportSource(cloud, opts.sourceId);

    if (!opts.compress)
        return writeLasUncompressed(src, outPath, opts, error);

    QTemporaryDir tmp(QFileInfo(outPath).absolutePath() + "/.ooc_export_XXXXXX");
    if (!tmp.isValid()) {
        if (error) *error = QObject::tr("Cannot create a temporary directory next to %1").arg(outPath);
        return false;
    }
    const QString tmpLas = tmp.path() + "/intermediate.las";

    // The uncompressed pass owns the first 90% of the progress bar; it is the
    // one doing the random I/O and is by far the slower of the two.
    ExportOptions phase1 = opts;
    phase1.compress = false;
    if (opts.progress)
        phase1.progress = [cb = opts.progress](int p) { cb(p * 9 / 10); };

    if (!writeLasUncompressed(src, tmpLas, phase1, error)) return false;

    ExportOptions phase2 = opts;
    if (opts.progress)
        phase2.progress = [cb = opts.progress](int p) { cb(90 + p / 10); };

    return recompressToLaz(tmpLas, outPath, phase2, error);
}

// ─────────────────────────────────────────────────────────────────────────────
//  E57 export
// ─────────────────────────────────────────────────────────────────────────────

#ifdef HAVE_E57
bool cwd::writeE57Scans(e57::Writer& writer, const ExportSource& src, const ExportOptions& opts,
                        int lo, int hi, QString* error)
{
    // ── Scan headers ─────────────────────────────────────────────────────────
    const QJsonObject scansDoc =
        QJsonDocument::fromJson(src.blob(OocBlobTag::E57Scans)).object();
    const QJsonArray scanArr = scansDoc.value("scans").toArray();
    if (scanArr.isEmpty()) {
        if (error) *error = QObject::tr("The archived E57 scan table is empty");
        return false;
    }

    const int      scanCount = scanArr.size();
    const uint32_t stride    = src.stride;
    const uint32_t mask      = src.canonMask;
    const int      srcIdxOff = src.srcIdxOff;

    const int offCart  = oocE57FieldOffset(mask, E57F_Cartesian);
    const int offSph   = oocE57FieldOffset(mask, E57F_Spherical);
    const int offTime  = oocE57FieldOffset(mask, E57F_TimeStamp);
    const int offInt   = oocE57FieldOffset(mask, E57F_Intensity);
    const int offNorm  = oocE57FieldOffset(mask, E57F_Normals);
    const int offRC    = oocE57FieldOffset(mask, E57F_RowCol);
    const int offCol   = oocE57FieldOffset(mask, E57F_ColorRgb16);
    const int offScan  = oocE57FieldOffset(mask, E57F_ScanIndex);
    const int offRet   = oocE57FieldOffset(mask, E57F_Returns);
    const int offFlags = oocE57FieldOffset(mask, E57F_InvalidFlags);

    // ── Pass 1: regroup points by scan ───────────────────────────────────────
    //
    //   The octree interleaves scans by geometry; an E57 file stores each scan
    //   as one contiguous compressed vector. Bridging the two means a regroup,
    //   and the regroup is done through spill files rather than in RAM: a
    //   twenty-scan terrestrial survey is exactly the case where holding even
    //   one scan's records in memory is not a given.
    QTemporaryDir tmp(opts.tempDir.isEmpty() ? QString() : opts.tempDir + "/.ooc_e57_XXXXXX");
    if (!tmp.isValid()) {
        if (error) *error = QObject::tr("Cannot create a temporary directory for the scan regroup");
        return false;
    }

    std::vector<std::ofstream> spill(static_cast<size_t>(scanCount));
    std::vector<int64_t>       spillCount(static_cast<size_t>(scanCount), 0);
    for (int s = 0; s < scanCount; ++s) {
        spill[static_cast<size_t>(s)].open(
            (tmp.path() + QString("/scan%1.bin").arg(s)).toStdString(),
            std::ios::binary | std::ios::trunc);
        if (!spill[static_cast<size_t>(s)]) {
            if (error) *error = QObject::tr("Cannot create the scan regroup temporary file");
            return false;
        }
    }

    const int mid = lo + (hi - lo) / 2;
    ExportOptions phase1 = opts;
    if (opts.progress) phase1.progress = [cb = opts.progress, lo, mid](int p) { cb(lo + p * (mid - lo) / 100); };

    const PointRule* e57rule = opts.rule && opts.rule->filters() ? opts.rule : nullptr;
    const bool grouped = forEachSourceRecord(src, [&](const uint8_t* rec) -> bool {
        if (e57rule && !e57rule->decide(src.pos.node, src.pos.index).keep) return true;
        int s = 0;
        if (offScan >= 0) {
            uint16_t si = 0;
            std::memcpy(&si, rec + offScan, 2);
            s = (si < scanCount) ? si : 0;
        }
        spill[static_cast<size_t>(s)].write(reinterpret_cast<const char*>(rec), stride);
        ++spillCount[static_cast<size_t>(s)];
        return static_cast<bool>(spill[static_cast<size_t>(s)]);
    }, phase1.progress);

    for (auto& sf : spill) sf.close();

    if (!grouped) {
        if (error) *error = QObject::tr("Failed while regrouping points by scan "
                                        "(out of temporary disk space?)");
        return false;
    }

    // ── Pass 2: the scans ──────────────────────────────────────────────────────
    constexpr size_t CHUNK = 65536;

    for (int s = 0; s < scanCount; ++s) {
        const int64_t n = spillCount[static_cast<size_t>(s)];
        if (n == 0) continue;

        e57::Data3D hdr;
        e57Data3DFromJson(scanArr[s].toObject(), hdr);
        hdr.pointCount = static_cast<size_t>(n);
        if (opts.hasTransform) composePose(opts.transform, hdr.pose);

        // A field the archive does not carry cannot be written back, and
        // declaring it anyway would produce a scan whose prototype promises
        // data that is never supplied. The declaration is narrowed to the
        // intersection of what the scan had and what was stored.
        auto& pf = hdr.pointFields;
        const bool haveCart = (offCart >= 0);
        const bool haveSph  = (offSph  >= 0);
        pf.cartesianXField = pf.cartesianXField && haveCart;
        pf.cartesianYField = pf.cartesianYField && haveCart;
        pf.cartesianZField = pf.cartesianZField && haveCart;
        pf.sphericalRangeField     = pf.sphericalRangeField     && haveSph;
        pf.sphericalAzimuthField   = pf.sphericalAzimuthField   && haveSph;
        pf.sphericalElevationField = pf.sphericalElevationField && haveSph;
        pf.intensityField    = pf.intensityField    && (offInt  >= 0);
        pf.colorRedField     = pf.colorRedField     && (offCol  >= 0);
        pf.colorGreenField   = pf.colorGreenField   && (offCol  >= 0);
        pf.colorBlueField    = pf.colorBlueField    && (offCol  >= 0);
        pf.rowIndexField     = pf.rowIndexField     && (offRC   >= 0);
        pf.columnIndexField  = pf.columnIndexField  && (offRC   >= 0);
        pf.returnIndexField  = pf.returnIndexField  && (offRet  >= 0);
        pf.returnCountField  = pf.returnCountField  && (offRet  >= 0);
        pf.timeStampField    = pf.timeStampField    && (offTime >= 0);
        pf.normalXField      = pf.normalXField      && (offNorm >= 0);
        pf.normalYField      = pf.normalYField      && (offNorm >= 0);
        pf.normalZField      = pf.normalZField      && (offNorm >= 0);
        pf.cartesianInvalidStateField = pf.cartesianInvalidStateField && (offFlags >= 0);
        pf.sphericalInvalidStateField = pf.sphericalInvalidStateField && (offFlags >= 0);
        pf.isIntensityInvalidField    = pf.isIntensityInvalidField    && (offFlags >= 0);
        pf.isColorInvalidField        = pf.isColorInvalidField        && (offFlags >= 0);
        pf.isTimeStampInvalidField    = pf.isTimeStampInvalidField    && (offFlags >= 0);

        // ── Per-chunk buffers ────────────────────────────────────────────
        std::vector<double>   bx(CHUNK), by(CHUNK), bz(CHUNK);
        std::vector<double>   sr(CHUNK), sa(CHUNK), se(CHUNK);
        std::vector<double>   bint(CHUNK), btime(CHUNK);
        std::vector<uint16_t> br(CHUNK), bg(CHUNK), bb(CHUNK);
        std::vector<int32_t>  brow(CHUNK), bcol(CHUNK);
        std::vector<int8_t>   bri(CHUNK), brc(CHUNK);
        std::vector<float>    bnx(CHUNK), bny(CHUNK), bnz(CHUNK);
        std::vector<int8_t>   ivC(CHUNK), ivS(CHUNK), ivI(CHUNK), ivL(CHUNK), ivT(CHUNK);

        e57::Data3DPointsDouble pd{};
        if (pf.cartesianXField) pd.cartesianX = bx.data();
        if (pf.cartesianYField) pd.cartesianY = by.data();
        if (pf.cartesianZField) pd.cartesianZ = bz.data();
        if (pf.sphericalRangeField)     pd.sphericalRange     = sr.data();
        if (pf.sphericalAzimuthField)   pd.sphericalAzimuth   = sa.data();
        if (pf.sphericalElevationField) pd.sphericalElevation = se.data();
        if (pf.intensityField)   pd.intensity  = bint.data();
        if (pf.colorRedField)    pd.colorRed   = br.data();
        if (pf.colorGreenField)  pd.colorGreen = bg.data();
        if (pf.colorBlueField)   pd.colorBlue  = bb.data();
        if (pf.rowIndexField)    pd.rowIndex    = brow.data();
        if (pf.columnIndexField) pd.columnIndex = bcol.data();
        if (pf.returnIndexField) pd.returnIndex = bri.data();
        if (pf.returnCountField) pd.returnCount = brc.data();
        if (pf.timeStampField)   pd.timeStamp   = btime.data();
        if (pf.normalXField) pd.normalX = bnx.data();
        if (pf.normalYField) pd.normalY = bny.data();
        if (pf.normalZField) pd.normalZ = bnz.data();
        if (pf.cartesianInvalidStateField) pd.cartesianInvalidState = ivC.data();
        if (pf.sphericalInvalidStateField) pd.sphericalInvalidState = ivS.data();
        if (pf.isIntensityInvalidField)    pd.isIntensityInvalid    = ivI.data();
        if (pf.isColorInvalidField)        pd.isColorInvalid        = ivL.data();
        if (pf.isTimeStampInvalidField)    pd.isTimeStampInvalid    = ivT.data();

        const int64_t dataIndex = writer.NewData3D(hdr);
        auto cvw = writer.SetUpData3DPointsData(dataIndex, CHUNK, pd);

        // ── Read the scan's spill back ───────────────────────────────────
        //   Sorted by source index when the archive carries one AND the
        //   scan's index table fits a modest budget. The fallback is spill
        //   order, which is still a complete and valid scan — the grid
        //   structure that order usually stands in for is carried
        //   explicitly by the row/column fields.
        std::vector<uint8_t> recs;
        std::vector<uint32_t> order;
        const int64_t scanBytes = n * stride;
        constexpr int64_t IN_RAM_LIMIT = 2'000'000'000LL;

        const bool sortInRam = opts.preserveOrder && srcIdxOff >= 0
                            && scanBytes < IN_RAM_LIMIT;
        if (opts.preserveOrder && srcIdxOff >= 0 && !sortInRam)
            qWarning() << "exportE57: scan" << s << "is too large to reorder in memory"
                       << "— writing in octree order";

        std::ifstream sf((tmp.path() + QString("/scan%1.bin").arg(s)).toStdString(),
                         std::ios::binary);
        if (!sf) {
            if (error) *error = QObject::tr("Cannot reopen the scan regroup file");
            return false;
        }

        if (sortInRam) {
            recs.resize(static_cast<size_t>(scanBytes));
            sf.read(reinterpret_cast<char*>(recs.data()), scanBytes);
            order.resize(static_cast<size_t>(n));
            for (uint32_t i = 0; i < order.size(); ++i) order[i] = i;
            std::sort(order.begin(), order.end(), [&](uint32_t a, uint32_t b) {
                uint64_t ia, ib;
                std::memcpy(&ia, recs.data() + static_cast<size_t>(a) * stride + srcIdxOff, 8);
                std::memcpy(&ib, recs.data() + static_cast<size_t>(b) * stride + srcIdxOff, 8);
                return ia < ib;
            });
        }

        std::vector<uint8_t> streamBuf;
        if (!sortInRam) streamBuf.resize(CHUNK * stride);

        int64_t done = 0;
        while (done < n) {
            const size_t take = static_cast<size_t>(std::min<int64_t>(CHUNK, n - done));

            if (!sortInRam) {
                sf.read(reinterpret_cast<char*>(streamBuf.data()),
                        static_cast<std::streamsize>(take * stride));
                if (static_cast<size_t>(sf.gcount()) != take * stride) {
                    if (error) *error = QObject::tr("Truncated scan regroup file");
                    return false;
                }
            }

            for (size_t i = 0; i < take; ++i) {
                const uint8_t* rec = sortInRam
                    ? recs.data() + static_cast<size_t>(order[static_cast<size_t>(done) + i]) * stride
                    : streamBuf.data() + i * stride;

                if (pd.cartesianX) {
                    std::memcpy(&bx[i], rec + offCart,      8);
                    std::memcpy(&by[i], rec + offCart + 8,  8);
                    std::memcpy(&bz[i], rec + offCart + 16, 8);
                }
                if (pd.sphericalRange) {
                    std::memcpy(&sr[i], rec + offSph,      8);
                    std::memcpy(&sa[i], rec + offSph + 8,  8);
                    std::memcpy(&se[i], rec + offSph + 16, 8);
                }
                if (pd.intensity) std::memcpy(&bint[i],  rec + offInt,  8);
                if (pd.timeStamp) std::memcpy(&btime[i], rec + offTime, 8);
                if (pd.colorRed) {
                    std::memcpy(&br[i], rec + offCol,     2);
                    std::memcpy(&bg[i], rec + offCol + 2, 2);
                    std::memcpy(&bb[i], rec + offCol + 4, 2);
                }
                if (pd.rowIndex) {
                    std::memcpy(&brow[i], rec + offRC,     4);
                    std::memcpy(&bcol[i], rec + offRC + 4, 4);
                }
                if (pd.returnIndex) {
                    bri[i] = static_cast<int8_t>(rec[offRet]);
                    brc[i] = static_cast<int8_t>(rec[offRet + 1]);
                }
                if (pd.normalX) {
                    std::memcpy(&bnx[i], rec + offNorm,     4);
                    std::memcpy(&bny[i], rec + offNorm + 4, 4);
                    std::memcpy(&bnz[i], rec + offNorm + 8, 4);
                }
                if (offFlags >= 0) {
                    ivC[i] = static_cast<int8_t>(rec[offFlags]);
                    ivS[i] = static_cast<int8_t>(rec[offFlags + 1]);
                    ivI[i] = static_cast<int8_t>(rec[offFlags + 2]);
                    ivL[i] = static_cast<int8_t>(rec[offFlags + 3]);
                    ivT[i] = static_cast<int8_t>(rec[offFlags + 4]);
                }
            }

            cvw.write(take);
            done += static_cast<int64_t>(take);

            if (opts.progress) {
                const int scanPct = static_cast<int>(done * 100 / n);
                opts.progress(mid + (s * 100 + scanPct) * (hi - mid) / (100 * scanCount));
            }
        }
        cvw.close();
    }

    return true;
}

void cwd::writeE57Images(e57::Writer& writer, const ExportSource& src, const ExportOptions& opts)
{
    // ── Images ───────────────────────────────────────────────────────────
    const QJsonArray images =
        QJsonDocument::fromJson(src.blob(OocBlobTag::E57Images)).object()
            .value("images").toArray();
    for (const auto& iv : images) {
        const QJsonObject io = iv.toObject();
        if (!io.contains("blobIndex")) continue;

        const int idx = io.value("blobIndex").toInt();
        QByteArray data = src.blob(OocBlobTag::E57ImgData, idx);
        if (data.isEmpty()) continue;

        e57::Image2D img;
        e57Image2DFromJson(io, img);
        if (opts.hasTransform) composePose(opts.transform, img.pose);
        const int64_t imgIndex = writer.NewImage2D(img);
        writer.WriteImage2DData(imgIndex,
                                static_cast<e57::Image2DType>(io.value("imageType").toInt()),
                                static_cast<e57::Image2DProjection>(io.value("projection").toInt()),
                                data.data(), 0, data.size());
    }

}
#endif

bool CloudWriter::exportE57(const OocCloud& cloud, const QString& outPath,
                            const ExportOptions& opts, QString* error)
{
#ifndef HAVE_E57
    (void)cloud; (void)outPath; (void)opts;
    if (error) *error = QObject::tr("E57 export requires libE57Format "
                                    "(git submodule update --init --recursive)");
    return false;
#else
    if (!canExportE57(cloud, opts.sourceId)) {
        if (error) *error = describeExportability(cloud, opts.sourceId);
        return false;
    }
    const ExportSource src = exportSource(cloud, opts.sourceId);
    const QJsonObject scansDoc = QJsonDocument::fromJson(src.blob(OocBlobTag::E57Scans)).object();
    ExportOptions o = opts;
    if (o.tempDir.isEmpty()) o.tempDir = QFileInfo(outPath).absolutePath();
    try {
        e57::WriterOptions wopts;
        wopts.guid = scansDoc.value("guid").toString(
                         QStringLiteral("{00000000-0000-0000-0000-000000000000}")).toStdString();
        const QString crs = o.replaceCrs ? o.crsWkt : src.crsWkt();
        wopts.coordinateMetadata = (o.replaceCrs || !crs.isEmpty())
            ? crs.toStdString()
            : scansDoc.value("coordinateMetadata").toString().toStdString();

        e57::Writer writer(outPath.toStdString(), wopts);
        if (!writer.IsOpen()) {
            if (error) *error = QObject::tr("Cannot create %1").arg(outPath);
            return false;
        }
        if (!writeE57Scans(writer, src, o, 0, 100, error)) return false;
        writeE57Images(writer, src, o);
        writer.Close();
        if (o.progress) o.progress(100);
        qInfo() << "exportE57:" << src.nPoints << "points →" << outPath;
        return true;
    } catch (const e57::E57Exception& ex) {
        if (error) *error = QObject::tr("E57 export failed: %1").arg(ex.what());
        return false;
    } catch (const std::exception& ex) {
        if (error) *error = QObject::tr("E57 export failed: %1").arg(ex.what());
        return false;
    }
#endif
}
