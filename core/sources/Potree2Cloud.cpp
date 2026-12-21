#include "Potree2Cloud.h"
#include "CloudReader.h"     // rgb16to8 / colorFromElevation

#include <QDebug>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <algorithm>
#include <chrono>
#include <cstring>
#include <deque>
#include <fstream>
#include <vector>

namespace {

// Node record as written by potree/PotreeConverter's indexer.cpp: 22 bytes,
// type(1) + childMask(1) + numPoints(4) + byteOffset(8) + byteSize(8).
constexpr int  kHierEntrySize = 22;
enum NodeType : uint8_t { TYPE_NORMAL = 0, TYPE_LEAF = 1, TYPE_PROXY = 2 };

struct HierEntry {
    uint8_t  type       = TYPE_LEAF;
    uint8_t  childMask   = 0;
    uint32_t numPoints   = 0;
    uint64_t byteOffset  = 0;
    uint64_t byteSize    = 0;
};

HierEntry readEntry(const char* p)
{
    HierEntry e;
    std::memcpy(&e.type,       p +  0, 1);
    std::memcpy(&e.childMask,  p +  1, 1);
    std::memcpy(&e.numPoints,  p +  2, 4);
    std::memcpy(&e.byteOffset, p +  6, 8);
    std::memcpy(&e.byteSize,   p + 14, 8);
    return e;
}

// Halves `box` along the child-bit convention the converter itself uses:
// bit2=x, bit1=y, bit0=z (see converter_utils.h childBoundingBoxOf). This is
// the OPPOSITE axis order from this codebase's own childIdx[x|y<<1|z<<2]
// convention, so callers remap when storing into NodeDesc.
void childBox(const double min[3], const double max[3], int potreeChildIdx,
             double outMin[3], double outMax[3])
{
    const double c[3] = {(min[0] + max[0]) * 0.5,
                         (min[1] + max[1]) * 0.5,
                         (min[2] + max[2]) * 0.5};
    const bool hi[3] = {(potreeChildIdx & 0b100) != 0,
                        (potreeChildIdx & 0b010) != 0,
                        (potreeChildIdx & 0b001) != 0};
    for (int a = 0; a < 3; ++a) {
        outMin[a] = hi[a] ? c[a]      : min[a];
        outMax[a] = hi[a] ? max[a]    : c[a];
    }
}

// Potree child bit (bit2=x,bit1=y,bit0=z) -> this codebase's childIdx slot
// (x | y<<1 | z<<2).
int remapChildSlot(int potreeChildIdx)
{
    const int x = (potreeChildIdx >> 2) & 1;
    const int y = (potreeChildIdx >> 1) & 1;
    const int z =  potreeChildIdx       & 1;
    return x | (y << 1) | (z << 2);
}

// One chunk still waiting to be walked: a byte range in hierarchy.bin whose
// first record re-describes `nodeIdx` (already allocated) with real data,
// followed by its actual children.
struct PendingChunk {
    uint64_t offset, size;
    int      nodeIdx;
    int      level;
    double   aabbMin[3], aabbMax[3];
};

} // namespace

// ── isPotree2File ───────────────────────────────────────────────────────────

bool Potree2Cloud::isPotree2File(const QString& path)
{
    QFileInfo fi(path);
    if (fi.fileName() != "metadata.json") return false;

    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) return false;

    QJsonParseError perr;
    const QJsonDocument doc = QJsonDocument::fromJson(f.readAll(), &perr);
    if (perr.error != QJsonParseError::NoError || !doc.isObject()) return false;

    const QString version = doc.object().value("version").toString();
    return version.startsWith("2.");
}

// ── load ────────────────────────────────────────────────────────────────────

bool Potree2Cloud::load(const QString& path, QString* error)
{
    try {
        return loadImpl(path, error);
    } catch (const std::exception& e) {
        nodes_.clear();
        parentOf_.clear();
        chunks_.clear();
        mapping_.unmap();
        if (error) *error = QString("malformed Potree 2.0 dataset: %1").arg(e.what());
        return false;
    }
}

bool Potree2Cloud::loadImpl(const QString& path, QString* error)
{
    auto fail = [&](const QString& msg) {
        if (error) *error = msg;
        qWarning() << "Potree2:" << msg;
        return false;
    };

    nodes_.clear();
    parentOf_.clear();
    chunks_.clear();
    mapping_.unmap();
    metrics_.reset();
    maxLevel_    = 0;
    totalPoints_ = 0;

    QFile jf(path);
    if (!jf.open(QIODevice::ReadOnly))
        return fail("cannot open " + path);

    QJsonParseError perr;
    const QJsonDocument doc = QJsonDocument::fromJson(jf.readAll(), &perr);
    if (perr.error != QJsonParseError::NoError || !doc.isObject())
        return fail("metadata.json parse error: " + perr.errorString());
    const QJsonObject root = doc.object();

    const QString encoding = root.value("encoding").toString("DEFAULT");
    if (encoding == "BROTLI")
        return fail("BROTLI-encoded Potree 2.0 datasets are not supported; "
                    "regenerate with --encoding UNCOMPRESSED");

    const QJsonObject hier = root.value("hierarchy").toObject();
    const int64_t firstChunkSize = hier.value("firstChunkSize").toVariant().toLongLong();
    if (firstChunkSize <= 0 || firstChunkSize % kHierEntrySize != 0)
        return fail("metadata.json: implausible hierarchy.firstChunkSize");

    const QJsonArray offA = root.value("offset").toArray();
    const QJsonArray scaA = root.value("scale").toArray();
    if (offA.size() != 3 || scaA.size() != 3)
        return fail("metadata.json: offset/scale must be 3-element arrays");
    for (int a = 0; a < 3; ++a) {
        offset_[a] = offA[a].toDouble();
        scale_[a]  = scaA[a].toDouble();
    }

    const QJsonObject bb = root.value("boundingBox").toObject();
    const QJsonArray  bbMin = bb.value("min").toArray();
    const QJsonArray  bbMax = bb.value("max").toArray();
    if (bbMin.size() != 3 || bbMax.size() != 3)
        return fail("metadata.json: boundingBox.min/max must be 3-element arrays");
    double rootMin[3], rootMax[3];
    for (int a = 0; a < 3; ++a) {
        rootMin[a] = bbMin[a].toDouble();
        rootMax[a] = bbMax[a].toDouble();
        origin_[a] = (rootMin[a] + rootMax[a]) * 0.5;
    }
    bmin_[0] = static_cast<float>(rootMin[0] - origin_[0]);
    bmin_[1] = static_cast<float>(rootMin[1] - origin_[1]);
    bmin_[2] = static_cast<float>(rootMin[2] - origin_[2]);
    bmax_[0] = static_cast<float>(rootMax[0] - origin_[0]);
    bmax_[1] = static_cast<float>(rootMax[1] - origin_[1]);
    bmax_[2] = static_cast<float>(rootMax[2] - origin_[2]);
    zmin_    = bmin_[2];
    zrange_  = std::max(1e-6f, bmax_[2] - bmin_[2]);

    spacing_     = root.value("spacing").toDouble();
    totalPoints_ = static_cast<uint64_t>(root.value("points").toVariant().toLongLong());

    // ── Attribute layout: cumulative byte offsets by name ────────────────────
    recordStride_ = 0;
    posOffset_    = -1;
    rgbOffset_    = -1;
    for (const QJsonValue& v : root.value("attributes").toArray()) {
        const QJsonObject a = v.toObject();
        const QString name = a.value("name").toString();
        const int     size = a.value("size").toInt();
        if (size <= 0) return fail("metadata.json: attribute '" + name + "' has non-positive size");
        if (name == "position") posOffset_ = recordStride_;
        else if (name == "rgb") rgbOffset_ = recordStride_;
        recordStride_ += size;
    }
    if (posOffset_ < 0)
        return fail("metadata.json: no 'position' attribute");

    // ── octree.bin / hierarchy.bin ────────────────────────────────────────────
    const QString dir = QFileInfo(path).absolutePath();
    if (!mapping_.map(dir + "/octree.bin"))
        return fail("cannot map octree.bin");

    QFile hf(dir + "/hierarchy.bin");
    if (!hf.open(QIODevice::ReadOnly))
        return fail("cannot open hierarchy.bin");
    const QByteArray hbuf = hf.readAll();
    if (static_cast<uint64_t>(hbuf.size()) < static_cast<uint64_t>(firstChunkSize))
        return fail("hierarchy.bin is smaller than hierarchy.firstChunkSize");

    // ── Walk the hierarchy, chunk by chunk ────────────────────────────────────
    // Node 0 = root, allocated up front so the first chunk's queue can refer
    // to it before its own record has been read.
    nodes_.emplace_back();
    chunks_.emplace_back();
    nodes_[0].selfIdx = 0;

    std::vector<PendingChunk> pending;
    pending.push_back(PendingChunk{0, static_cast<uint64_t>(firstChunkSize), 0, 0, {}, {}});
    for (int a = 0; a < 3; ++a) { pending[0].aabbMin[a] = rootMin[a]; pending[0].aabbMax[a] = rootMax[a]; }

    while (!pending.empty()) {
        const PendingChunk chunk = pending.back();
        pending.pop_back();

        if (chunk.offset >= static_cast<uint64_t>(hbuf.size()) ||
            chunk.size == 0 || chunk.size % kHierEntrySize != 0 ||
            chunk.size > static_cast<uint64_t>(hbuf.size()) - chunk.offset)
            return fail("hierarchy.bin: chunk at " + QString::number(chunk.offset) +
                       " has invalid size " + QString::number(chunk.size));

        struct QItem { int nodeIdx; int level; double aabbMin[3], aabbMax[3]; };
        std::deque<QItem> queue;
        QItem seed; seed.nodeIdx = chunk.nodeIdx; seed.level = chunk.level;
        for (int a = 0; a < 3; ++a) { seed.aabbMin[a] = chunk.aabbMin[a]; seed.aabbMax[a] = chunk.aabbMax[a]; }
        queue.push_back(seed);

        uint64_t cursor = chunk.offset;
        const uint64_t chunkEnd = chunk.offset + chunk.size;

        while (!queue.empty()) {
            if (cursor + kHierEntrySize > chunkEnd)
                return fail("hierarchy.bin: chunk ran out of records unexpectedly");

            const QItem item = queue.front();
            queue.pop_front();
            const HierEntry e = readEntry(hbuf.constData() + cursor);
            cursor += kHierEntrySize;

            NodeDesc& nd = nodes_[static_cast<size_t>(item.nodeIdx)];
            nd.selfIdx   = item.nodeIdx;
            nd.level     = item.level;
            for (int a = 0; a < 3; ++a) {
                nd.bmin[a] = static_cast<float>(item.aabbMin[a] - origin_[a]);
                nd.bmax[a] = static_cast<float>(item.aabbMax[a] - origin_[a]);
            }
            maxLevel_ = std::max(maxLevel_, item.level);

            if (e.type == TYPE_PROXY) {
                // No real point data here; the nested chunk's first record
                // re-describes this same node and supplies it.
                PendingChunk next;
                next.offset = e.byteOffset; next.size = e.byteSize;
                next.nodeIdx = item.nodeIdx; next.level = item.level;
                for (int a = 0; a < 3; ++a) { next.aabbMin[a] = item.aabbMin[a]; next.aabbMax[a] = item.aabbMax[a]; }
                pending.push_back(next);
                continue;
            }

            chunks_[static_cast<size_t>(item.nodeIdx)] =
                Chunk{e.byteOffset, e.byteSize, e.numPoints};
            nd.dataOffset = e.byteOffset;
            nd.pointCount = e.numPoints;
            nd.childMask  = 0;
            for (int c = 0; c < 8; ++c) nd.childIdx[c] = -1;

            for (int c = 0; c < 8; ++c) {
                if (!((e.childMask >> c) & 1)) continue;

                double cMin[3], cMax[3];
                childBox(item.aabbMin, item.aabbMax, c, cMin, cMax);

                const int childIdx = static_cast<int>(nodes_.size());
                nodes_.emplace_back();
                chunks_.emplace_back();

                // Re-index into nodes_ rather than reuse `nd`: emplace_back()
                // above may have reallocated the vector, which would leave
                // `nd` dangling.
                const int slot = remapChildSlot(c);
                nodes_[static_cast<size_t>(item.nodeIdx)].childIdx[slot] = childIdx;
                nodes_[static_cast<size_t>(item.nodeIdx)].childMask |=
                    static_cast<uint8_t>(1u << slot);

                QItem child; child.nodeIdx = childIdx; child.level = item.level + 1;
                for (int a = 0; a < 3; ++a) { child.aabbMin[a] = cMin[a]; child.aabbMax[a] = cMax[a]; }
                queue.push_back(child);
            }
        }
    }

    buildParentMap();
    path_ = path;

    uint64_t hierPoints = 0;
    for (const Chunk& c : chunks_) hierPoints += c.pointCount;
    if (hierPoints != totalPoints_) {
        qInfo() << "Potree2: metadata.json claims" << totalPoints_
                << "points, hierarchy accounts for" << hierPoints;
        totalPoints_ = hierPoints;
    }

    qInfo() << "Loaded Potree2:" << totalPoints_ << "pts," << nodes_.size()
            << "nodes, depth" << maxLevel_
            << ", record stride" << recordStride_ << "B"
            << ", rgb=" << (rgbOffset_ >= 0 ? "yes" : "no")
            << "from" << path;
    return true;
}

// ── decodeRecord ────────────────────────────────────────────────────────────

void Potree2Cloud::decodeRecord(const char* rec, Point3f& out) const
{
    int32_t rx, ry, rz;
    std::memcpy(&rx, rec + posOffset_ + 0, 4);
    std::memcpy(&ry, rec + posOffset_ + 4, 4);
    std::memcpy(&rz, rec + posOffset_ + 8, 4);

    out.x = static_cast<float>(rx * scale_[0] + offset_[0] - origin_[0]);
    out.y = static_cast<float>(ry * scale_[1] + offset_[1] - origin_[1]);
    out.z = static_cast<float>(rz * scale_[2] + offset_[2] - origin_[2]);

    if (rgbOffset_ >= 0) {
        uint16_t R, G, B;
        std::memcpy(&R, rec + rgbOffset_,     2);
        std::memcpy(&G, rec + rgbOffset_ + 2, 2);
        std::memcpy(&B, rec + rgbOffset_ + 4, 2);
        out.r = CloudReader::rgb16to8(R);
        out.g = CloudReader::rgb16to8(G);
        out.b = CloudReader::rgb16to8(B);
    } else {
        CloudReader::colorFromElevation((out.z - zmin_) / zrange_, out.r, out.g, out.b);
    }
    out.pad = 0;
}

// ── loadNodeData ────────────────────────────────────────────────────────────

void Potree2Cloud::prefetchNode(int nodeIdx) const
{
    const Chunk& c = chunks_[static_cast<size_t>(nodeIdx)];
    mapping_.prefetch(c.offset, c.byteSize);
}

bool Potree2Cloud::loadNodeData(int nodeIdx, std::vector<Point3f>& out) const
{
    const Chunk& c = chunks_[static_cast<size_t>(nodeIdx)];
    out.resize(c.pointCount);
    if (c.pointCount == 0) return true;
    if (!mapping_.valid() || c.offset + c.byteSize > mapping_.size()) return false;

    const auto tIo0 = std::chrono::steady_clock::now();
    const char* base = mapping_.data() + c.offset;
    const auto tIo1 = std::chrono::steady_clock::now();

    for (uint32_t i = 0; i < c.pointCount; ++i)
        decodeRecord(base + static_cast<size_t>(i) * recordStride_, out[i]);

    const auto tEnd = std::chrono::steady_clock::now();
    const auto ns = [](auto a, auto b) {
        return static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(b - a).count());
    };

    auto& m = metrics_;
    m.nodeLoads.fetch_add(1, std::memory_order_relaxed);
    m.pointsDelivered.fetch_add(c.pointCount, std::memory_order_relaxed);
    m.storageBytesRead.fetch_add(c.byteSize, std::memory_order_relaxed);
    m.pointBytesDelivered.fetch_add(
        static_cast<uint64_t>(c.pointCount) * sizeof(Point3f), std::memory_order_relaxed);
    m.ioNanos.fetch_add(ns(tIo0, tIo1), std::memory_order_relaxed);
    m.decodeNanos.fetch_add(ns(tIo1, tEnd), std::memory_order_relaxed);
    return true;
}

// ── storageBytes / formatDetails ────────────────────────────────────────────

uint64_t Potree2Cloud::storageBytes() const
{
    const QFileInfo dir(path_);
    uint64_t total = mapping_.valid() ? mapping_.size() : 0;
    total += static_cast<uint64_t>(QFileInfo(dir.absolutePath() + "/hierarchy.bin").size());
    total += static_cast<uint64_t>(QFileInfo(path_).size());
    return total;
}

QString Potree2Cloud::formatDetails() const
{
    return QString("Potree 2.0 · %1 B/pt record · %2 nodes · depth %3 · "
                   "spacing %4 · rgb %5 · mmap %6")
        .arg(recordStride_)
        .arg(nodes_.size())
        .arg(maxLevel_)
        .arg(spacing_, 0, 'g', 4)
        .arg(rgbOffset_ >= 0 ? "yes" : "no")
        .arg(mapping_.valid() ? "yes" : "no");
}
