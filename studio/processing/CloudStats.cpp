#include "CloudStats.h"
#include "OocCloud.h"
#include "PointAttributes.h"
#include <QFile>
#include <QFileInfo>
#include <QSaveFile>
#include <algorithm>
#include <cstring>
#include <vector>

// Smallest sample that still pins the 1st/99th percentiles to within a few
// levels out of 255 (Piazza: 480 k points → ±3).
static constexpr uint64_t kMinSample = 1'000'000;

static constexpr char     kStatsMagic[8] = { 'O','O','C','S','T','A','T','1' };
static constexpr uint32_t kStatsVersion  = 2;   // v2: adds the intensity histogram

// Sidecar layout (little-endian, as written by this machine):
//   char[8]  magic "OOCSTAT1"
//   uint32   version
//   int32    maxLevel
//   uint64   cloud file size          ┐
//   int64    cloud file mtime (ms)    ├ identity: any mismatch → recompute
//   uint64   cloud totalPoints        ┘
//   uint64   sampled
//   uint64   hist[3][256]
//   uint8    hasIntensity
//   double   intensityLo, intensityHi
//   uint64   intensitySampled
//   uint64   intensityHist[256]        (present only if hasIntensity)
struct StatsHeader {
    char     magic[8];
    uint32_t version;
    int32_t  maxLevel;
    uint64_t fileSize;
    int64_t  fileMtimeMs;
    uint64_t totalPoints;
    uint64_t sampled;
    uint8_t  hasIntensity;
    double   intensityLo;
    double   intensityHi;
    uint64_t intensitySampled;
};

int CloudStats::quantile(Channel c, double q) const
{
    if (sampled == 0) return 0;
    const double target = q * static_cast<double>(sampled);
    uint64_t cum = 0;
    for (int v = 0; v < 256; ++v) {
        cum += hist[c][v];
        if (static_cast<double>(cum) > target) return v;
    }
    return 255;
}

double CloudStats::intensityQuantile(double q) const
{
    if (!hasIntensity || intensitySampled == 0) return 0.0;
    const double target = q * static_cast<double>(intensitySampled);
    uint64_t cum = 0;
    for (int v = 0; v < 256; ++v) {
        cum += intensityHist[v];
        if (static_cast<double>(cum) > target)
            return intensityLo + (v + 0.5) * (intensityHi - intensityLo) / 256.0;
    }
    return intensityHi;
}

CloudStats CloudStats::compute(const ICloudSource& cloud)
{
    CloudStats st;

    // Metadata only: pick the shallowest level whose cumulative count is enough.
    std::vector<uint64_t> perLevel;
    for (int i = 0; i < cloud.nodeCount(); ++i) {
        const NodeDesc& nd = cloud.node(i);
        if (nd.level < 0) continue;
        if (static_cast<size_t>(nd.level) >= perLevel.size()) perLevel.resize(nd.level + 1, 0);
        perLevel[nd.level] += nd.pointCount;
    }
    uint64_t cum = 0;
    for (size_t lv = 0; lv < perLevel.size(); ++lv) {
        cum += perLevel[lv];
        st.maxLevel = static_cast<int>(lv);
        if (cum >= kMinSample) break;
    }

    // Real intensity is only reachable through OocCloud's parallel attribute
    // stream (see AttrColoring.h) — CopcCloud/Potree1Cloud/Potree2Cloud carry
    // no such stream today.
    const OocCloud* ooc = dynamic_cast<const OocCloud*>(&cloud);
    const bool wantIntensity =
        ooc && ooc->hasAttributes() && attrFieldAvailable(*ooc, AttrField::Intensity);

    std::vector<Point3f> buf;
    std::vector<uint8_t> attrBuf;
    std::vector<double>  intensitySample;
    if (wantIntensity) intensitySample.reserve(kMinSample);

    // Field location resolved once, not once per point (see AttrDecoder).
    const AttrDecoder intensityOf = wantIntensity
        ? makeAttrDecoder(*ooc, AttrField::Intensity) : AttrDecoder{};

    for (int i = 0; i < cloud.nodeCount(); ++i) {
        const NodeDesc& nd = cloud.node(i);
        if (nd.level < 0 || nd.level > st.maxLevel || nd.pointCount == 0) continue;
        const Point3f* pts = cloud.nodeDataView(i);
        if (!pts) {
            if (!cloud.loadNodeData(i, buf)) continue;
            pts = buf.data();
        }
        OocAttrRecords attrs;   // fixed stride, or per-source runs (merged file)
        if (wantIntensity) {
            const uint8_t* block = ooc->nodeAttrView(i);
            if (!block && ooc->loadNodeAttr(i, attrBuf)) block = attrBuf.data();
            if (block) attrs = ooc->attrRecords(i, block);
        }
        for (uint32_t k = 0; k < nd.pointCount; ++k) {
            ++st.hist[R][pts[k].r];
            ++st.hist[G][pts[k].g];
            ++st.hist[B][pts[k].b];
            if (attrs.valid())
                intensitySample.push_back(intensityOf(attrs[k]));
        }
        st.sampled += nd.pointCount;
    }

    if (!intensitySample.empty()) {
        double lo = intensitySample.front(), hi = intensitySample.front();
        for (double v : intensitySample) { lo = std::min(lo, v); hi = std::max(hi, v); }
        if (hi > lo) {
            st.hasIntensity     = true;
            st.intensityLo      = lo;
            st.intensityHi      = hi;
            st.intensitySampled = intensitySample.size();
            const double scale = 255.0 / (hi - lo);
            for (double v : intensitySample) {
                const int bin = std::clamp(static_cast<int>((v - lo) * scale), 0, 255);
                ++st.intensityHist[bin];
            }
        }
    }
    return st;
}

bool CloudStats::rekeySidecar(const QString& cloudPath, uint64_t oldSize, int64_t oldMtimeMs)
{
    QFile f(cloudPath + ".ooc1stats");
    if (!f.open(QIODevice::ReadWrite)) return false;
    StatsHeader h{};
    if (f.read(reinterpret_cast<char*>(&h), sizeof h) != sizeof h
        || std::memcmp(h.magic, kStatsMagic, sizeof kStatsMagic) != 0
        || h.version != kStatsVersion
        || h.fileSize != oldSize || h.fileMtimeMs != oldMtimeMs)
        return false;
    const QFileInfo fi(cloudPath);
    h.fileSize    = static_cast<uint64_t>(fi.size());
    h.fileMtimeMs = fi.lastModified().toMSecsSinceEpoch();
    // Same length, rewritten in place: either the old key or the new one
    // ends up on disk, and both are consistent headers.
    return f.seek(0) && f.write(reinterpret_cast<const char*>(&h), sizeof h) == sizeof h;
}

CloudStats CloudStats::loadOrCompute(const ICloudSource& cloud, const QString& cloudPath)
{
    const QString   sidecar = cloudPath + ".ooc1stats";
    const QFileInfo fi(cloudPath);
    const uint64_t  fileSize = static_cast<uint64_t>(fi.size());
    const int64_t   mtimeMs  = fi.lastModified().toMSecsSinceEpoch();

    QFile in(sidecar);
    if (in.open(QIODevice::ReadOnly)) {
        StatsHeader h{};
        CloudStats  st;
        const bool ok =
               in.read(reinterpret_cast<char*>(&h), sizeof h) == sizeof h
            && std::memcmp(h.magic, kStatsMagic, sizeof kStatsMagic) == 0
            && h.version     == kStatsVersion
            && h.fileSize    == fileSize
            && h.fileMtimeMs == mtimeMs
            && h.totalPoints == cloud.totalPoints()
            && in.read(reinterpret_cast<char*>(st.hist.data()), sizeof st.hist) == sizeof st.hist
            && (!h.hasIntensity
                || in.read(reinterpret_cast<char*>(st.intensityHist.data()), sizeof st.intensityHist)
                       == sizeof st.intensityHist);
        if (ok && h.sampled > 0) {
            st.sampled         = h.sampled;
            st.maxLevel        = h.maxLevel;
            st.hasIntensity    = h.hasIntensity != 0;
            st.intensityLo     = h.intensityLo;
            st.intensityHi     = h.intensityHi;
            st.intensitySampled = h.intensitySampled;
            return st;
        }
    }

    CloudStats st = compute(cloud);
    if (!st.valid()) return st;

    // QSaveFile: a crash mid-write never leaves a truncated sidecar behind.
    QSaveFile out(sidecar);
    if (out.open(QIODevice::WriteOnly)) {
        StatsHeader h{};
        std::memcpy(h.magic, kStatsMagic, sizeof kStatsMagic);
        h.version     = kStatsVersion;
        h.maxLevel    = st.maxLevel;
        h.fileSize    = fileSize;
        h.fileMtimeMs = mtimeMs;
        h.totalPoints       = cloud.totalPoints();
        h.sampled           = st.sampled;
        h.hasIntensity      = st.hasIntensity ? 1 : 0;
        h.intensityLo       = st.intensityLo;
        h.intensityHi       = st.intensityHi;
        h.intensitySampled  = st.intensitySampled;
        out.write(reinterpret_cast<const char*>(&h), sizeof h);
        out.write(reinterpret_cast<const char*>(st.hist.data()), sizeof st.hist);
        if (st.hasIntensity)
            out.write(reinterpret_cast<const char*>(st.intensityHist.data()), sizeof st.intensityHist);
        out.commit();
    }
    return st;
}
