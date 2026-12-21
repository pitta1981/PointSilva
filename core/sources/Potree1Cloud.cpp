#include "Potree1Cloud.h"
#include "CloudReader.h"     // colorFromElevation
#include "ParallelFor.h"

#include <QDebug>
#include <QFile>
#include <QDir>
#include <QFileInfo>
#include <QHash>
#include <QMutex>
#include <QThread>
#include <QThreadPool>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <algorithm>
#include <chrono>
#include <cstring>
#include <deque>
#include <vector>

#ifdef __APPLE__
#include <fcntl.h>
#include <sys/attr.h>
#include <sys/vnode.h>
#include <unistd.h>
#endif

namespace {

// One 5-byte .hrc record, as written by PotreeWriter.cpp's hierarchy flush:
// childMask(1) + numAccepted(4, LE).
struct HrcEntry {
    uint8_t  childMask = 0;
    uint32_t numPoints = 0;
};

HrcEntry readEntry(const char* p)
{
    HrcEntry e;
    std::memcpy(&e.childMask, p + 0, 1);
    std::memcpy(&e.numPoints, p + 1, 4);
    return e;
}

// Halves `box` along the child-bit convention PotreeConverter's childAABB()
// uses: bit2=x, bit1=y, bit0=z — the OPPOSITE axis order from this
// codebase's own childIdx[x|y<<1|z<<2] convention, so callers remap.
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
        outMin[a] = hi[a] ? c[a]   : min[a];
        outMax[a] = hi[a] ? max[a] : c[a];
    }
}

int remapChildSlot(int potreeChildIdx)
{
    const int x = (potreeChildIdx >> 2) & 1;
    const int y = (potreeChildIdx >> 1) & 1;
    const int z =  potreeChildIdx       & 1;
    return x | (y << 1) | (z << 2);
}

// A chunk still waiting to be walked: the .hrc file rooted at `nodeIdx`
// (already allocated), whose first record re-describes it.
struct PendingChunk {
    QString digits;
    int     nodeIdx;
    int     level;
    double  aabbMin[3], aabbMax[3];
    bool    announced = true;   // the parent chunk's record listed children
};

// ── Octree directory index ──────────────────────────────────────────────────
//
// Every file the hierarchy walk needs to know about — each node's .bin (for
// its size) and each chunk's .hrc (for its records) — is named
// r<digits>.<ext>, and the digits alone identify the node whatever directory
// it sits in. Asking the filesystem one node at a time (a stat per .bin, an
// open per .hrc, including the probes for boundary nodes that turn out to be
// leaves) costs a cold metadata round trip each: ~40 us per node, seconds on a
// 100k-node octree. Listing each directory ONCE instead returns every entry's
// name and size in bulk, and the directories are independent, so they are
// listed concurrently to keep the storage queue full. The .hrc files are tiny
// and are read in the same pass.
struct DirEntry {
    QString name;
    int64_t size  = 0;
    bool    isDir = false;
};

#ifdef __APPLE__
// getattrlistbulk: names, types and sizes of a whole directory in a few
// syscalls, without a per-file stat.
bool listDir(const QString& dir, std::vector<DirEntry>& out)
{
    const int fd = ::open(QFile::encodeName(dir).constData(), O_RDONLY | O_DIRECTORY);
    if (fd < 0) return false;

    attrlist al{};
    al.bitmapcount = ATTR_BIT_MAP_COUNT;
    al.commonattr  = ATTR_CMN_RETURNED_ATTRS | ATTR_CMN_NAME | ATTR_CMN_OBJTYPE;
    al.fileattr    = ATTR_FILE_DATALENGTH;

    // One buffer per thread, reused across directories: a fresh 64 KiB per
    // call would cost more than the listing itself on a warm cache.
    alignas(8) thread_local char buf[64 * 1024];
    for (;;) {
        const int n = ::getattrlistbulk(fd, &al, buf, sizeof buf, 0);
        if (n < 0) { ::close(fd); return false; }
        if (n == 0) break;
        const char* entry = buf;
        for (int i = 0; i < n; ++i) {
            uint32_t len;
            std::memcpy(&len, entry, sizeof len);
            const char* field = entry + sizeof len;

            attribute_set_t returned;
            std::memcpy(&returned, field, sizeof returned);
            field += sizeof returned;

            attrreference_t nameRef;
            std::memcpy(&nameRef, field, sizeof nameRef);
            const char* name = field + nameRef.attr_dataoffset;
            field += sizeof nameRef;

            fsobj_type_t type = VNON;
            if (returned.commonattr & ATTR_CMN_OBJTYPE) {
                std::memcpy(&type, field, sizeof type);
                field += sizeof type;
            }
            off_t size = 0;
            if (returned.fileattr & ATTR_FILE_DATALENGTH)
                std::memcpy(&size, field, sizeof size);

            DirEntry e;
            e.name  = QFile::decodeName(name);
            e.isDir = type == VDIR;
            e.size  = static_cast<int64_t>(size);
            out.push_back(std::move(e));
            entry += len;
        }
    }
    ::close(fd);
    return true;
}
#else
// Portable fallback. On Windows the directory enumeration itself carries the
// sizes; elsewhere QFileInfo stats each entry, which is no worse than before.
bool listDir(const QString& dir, std::vector<DirEntry>& out)
{
    QDir d(dir);
    if (!d.exists()) return false;
    const QFileInfoList infos =
        d.entryInfoList(QDir::Files | QDir::Dirs | QDir::NoDotAndDotDot | QDir::Hidden);
    for (const QFileInfo& fi : infos) {
        DirEntry e;
        e.name  = fi.fileName();
        e.isDir = fi.isDir();
        e.size  = e.isDir ? 0 : fi.size();
        out.push_back(std::move(e));
    }
    return true;
}
#endif

struct OctreeIndex {
    QHash<QString, int64_t>    binSize;   // digits -> .bin bytes
    QHash<QString, QByteArray> hrc;       // digits -> .hrc contents
};

// Breadth-first over the directory tree under `root`, each level's
// directories listed in parallel. Returns false only if `root` itself
// cannot be listed.
bool indexOctree(const QString& root, OctreeIndex& idx)
{
    QThreadPool pool;
    // Metadata reads are latency-bound, not CPU-bound: more requests in
    // flight than cores is what keeps an SSD busy. Cold open of a
    // 10.7k-node / 3.2k-directory octree: 1 thread 257 ms, 8 → 162,
    // 32 → 121, 64 → 113.
    pool.setMaxThreadCount(std::max(32, QThread::idealThreadCount()));

    std::vector<QString> frontier{root};
    bool rootOk = false;
    bool first  = true;
    QMutex mu;
    while (!frontier.empty()) {
        std::vector<QString> next;
        parallelFor(&pool, static_cast<int>(frontier.size()), [&](int i) {
            const QString& dir = frontier[static_cast<size_t>(i)];
            std::vector<DirEntry> entries;
            if (!listDir(dir, entries)) return;

            std::vector<QString> subdirs;
            std::vector<std::pair<QString, int64_t>> bins;
            std::vector<std::pair<QString, QByteArray>> hrcs;
            for (const DirEntry& e : entries) {
                if (e.isDir) {
                    if (!e.name.startsWith('.')) subdirs.push_back(dir + "/" + e.name);
                    continue;
                }
                if (e.name.size() < 5 || e.name[0] != 'r') continue;
                const QString digits = e.name.mid(1, e.name.size() - 5);
                if (e.name.endsWith(".bin")) {
                    bins.emplace_back(digits, e.size);
                } else if (e.name.endsWith(".hrc")) {
                    QFile hf(dir + "/" + e.name);
                    if (hf.open(QIODevice::ReadOnly))
                        hrcs.emplace_back(digits, hf.readAll());
                }
            }

            QMutexLocker lock(&mu);
            for (auto& b : bins) idx.binSize.insert(b.first, b.second);
            for (auto& h : hrcs) idx.hrc.insert(h.first, std::move(h.second));
            for (auto& s : subdirs) next.push_back(std::move(s));
        });
        if (first) { rootOk = !idx.binSize.isEmpty() || !idx.hrc.isEmpty(); first = false; }
        frontier.swap(next);
    }
    return rootOk;
}

} // namespace

// ── isPotree1File ───────────────────────────────────────────────────────────

bool Potree1Cloud::isPotree1File(const QString& path)
{
    QFileInfo fi(path);
    if (fi.fileName() != "cloud.js") return false;

    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) return false;

    QJsonParseError perr;
    const QJsonDocument doc = QJsonDocument::fromJson(f.readAll(), &perr);
    if (perr.error != QJsonParseError::NoError || !doc.isObject()) return false;

    return doc.object().value("pointAttributes").isArray();
}

// ── load ────────────────────────────────────────────────────────────────────

bool Potree1Cloud::load(const QString& path, QString* error)
{
    try {
        return loadImpl(path, error);
    } catch (const std::exception& e) {
        nodes_.clear();
        parentOf_.clear();
        nodeFile_.clear();
        nodeAabbMin_.clear();
        if (error) *error = QString("malformed Potree 1.x dataset: %1").arg(e.what());
        return false;
    }
}

QString Potree1Cloud::hierarchyPathFor(const QString& digits) const
{
    QString path = "r/";
    const int numParts = digits.size() / hierarchyStepSize_;
    for (int i = 0; i < numParts; ++i)
        path += digits.mid(i * hierarchyStepSize_, hierarchyStepSize_) + "/";
    return path;
}

bool Potree1Cloud::loadImpl(const QString& path, QString* error)
{
    auto fail = [&](const QString& msg) {
        if (error) *error = msg;
        qWarning() << "Potree1:" << msg;
        return false;
    };

    nodes_.clear();
    parentOf_.clear();
    nodeFile_.clear();
    nodeAabbMin_.clear();
    metrics_.reset();
    maxLevel_    = 0;
    totalPoints_ = 0;

    QFile jf(path);
    if (!jf.open(QIODevice::ReadOnly))
        return fail("cannot open " + path);

    QJsonParseError perr;
    const QJsonDocument doc = QJsonDocument::fromJson(jf.readAll(), &perr);
    if (perr.error != QJsonParseError::NoError || !doc.isObject())
        return fail("cloud.js parse error: " + perr.errorString());
    const QJsonObject root = doc.object();

    const QJsonArray pa = root.value("pointAttributes").toArray();
    if (pa.isEmpty())
        return fail("cloud.js: pointAttributes must be a non-empty array "
                    "(LAS/LAZ output is not supported)");

    recordStride_ = 0;
    posOffset_    = -1;
    rgbOffset_    = -1;
    for (const QJsonValue& v : pa) {
        const QJsonObject a = v.toObject();
        const QString name = a.value("name").toString();
        const int     size = a.value("size").toInt();
        if (size <= 0) return fail("cloud.js: attribute '" + name + "' has non-positive size");
        if (name == "POSITION_CARTESIAN") posOffset_ = recordStride_;
        else if (name == "RGBA")          rgbOffset_ = recordStride_;
        recordStride_ += size;
    }
    if (posOffset_ < 0)
        return fail("cloud.js: no POSITION_CARTESIAN attribute");

    scale_             = root.value("scale").toDouble(1.0);
    hierarchyStepSize_ = root.value("hierarchyStepSize").toInt(5);
    if (hierarchyStepSize_ <= 0)
        return fail("cloud.js: implausible hierarchyStepSize");
    octreeDir_ = root.value("octreeDir").toString("data");
    totalPoints_ = static_cast<uint64_t>(root.value("points").toVariant().toLongLong());

    const QJsonObject bb = root.value("boundingBox").toObject();
    if (!bb.contains("lx") || !bb.contains("ux"))
        return fail("cloud.js: missing boundingBox");
    double rootMin[3] = {bb.value("lx").toDouble(), bb.value("ly").toDouble(), bb.value("lz").toDouble()};
    double rootMax[3] = {bb.value("ux").toDouble(), bb.value("uy").toDouble(), bb.value("uz").toDouble()};
    for (int a = 0; a < 3; ++a) origin_[a] = (rootMin[a] + rootMax[a]) * 0.5;
    bmin_[0] = static_cast<float>(rootMin[0] - origin_[0]);
    bmin_[1] = static_cast<float>(rootMin[1] - origin_[1]);
    bmin_[2] = static_cast<float>(rootMin[2] - origin_[2]);
    bmax_[0] = static_cast<float>(rootMax[0] - origin_[0]);
    bmax_[1] = static_cast<float>(rootMax[1] - origin_[1]);
    bmax_[2] = static_cast<float>(rootMax[2] - origin_[2]);
    zmin_    = bmin_[2];
    zrange_  = std::max(1e-6f, bmax_[2] - bmin_[2]);

    baseDir_ = QFileInfo(path).absolutePath();

    // ── List the octree directories once: every .bin size and .hrc body ────
    OctreeIndex index;
    const QString hierRoot = baseDir_ + "/" + octreeDir_ + "/r";
    if (!indexOctree(hierRoot, index))
        return fail("cannot read hierarchy directory " + hierRoot);

    // ── Walk the .hrc chain, one chunk (= file) at a time ────────────────────
    nodes_.emplace_back();
    nodes_[0].selfIdx = 0;
    nodeFile_.emplace_back();
    nodeAabbMin_.resize(3, 0.0);

    std::vector<PendingChunk> pending;
    PendingChunk root0; root0.digits = ""; root0.nodeIdx = 0; root0.level = 0;
    for (int a = 0; a < 3; ++a) { root0.aabbMin[a] = rootMin[a]; root0.aabbMax[a] = rootMax[a]; }
    pending.push_back(root0);

    bool sawRoot = false;
    while (!pending.empty()) {
        const PendingChunk chunk = pending.back();
        pending.pop_back();

        const auto hit = index.hrc.constFind(chunk.digits);
        if (hit == index.hrc.constEnd()) {
            const QString hrcPath = baseDir_ + "/" + octreeDir_ + "/" +
                hierarchyPathFor(chunk.digits) + "r" + chunk.digits + ".hrc";
            if (chunk.nodeIdx == 0) return fail("cannot open root hierarchy file " + hrcPath);
            if (chunk.announced)
                qWarning() << "Potree1: missing expected hierarchy chunk" << hrcPath
                          << "- treating node as a leaf";
            continue;
        }
        const QByteArray buf = hit.value();
        sawRoot = sawRoot || chunk.nodeIdx == 0;

        struct QItem { int nodeIdx; int level; QString digits; double aabbMin[3], aabbMax[3]; };
        std::deque<QItem> queue;
        QItem seed; seed.nodeIdx = chunk.nodeIdx; seed.level = chunk.level; seed.digits = chunk.digits;
        for (int a = 0; a < 3; ++a) { seed.aabbMin[a] = chunk.aabbMin[a]; seed.aabbMax[a] = chunk.aabbMax[a]; }
        queue.push_back(seed);

        int cursor = 0;
        while (!queue.empty()) {
            if (cursor + 5 > buf.size()) break;   // chunk exhausted (defensive)

            const QItem item = queue.front();
            queue.pop_front();
            const HrcEntry e = readEntry(buf.constData() + cursor);
            cursor += 5;

            const QString binPath =
                baseDir_ + "/" + octreeDir_ + "/" + hierarchyPathFor(item.digits) +
                "r" + item.digits + ".bin";

            // The node's TRUE point count is its file size / stride, not the
            // .hrc counter. PotreeConverter 1.7 only increments numAccepted
            // for points admitted into an INNER node's Poisson subsample
            // (PWNode::add); points that come to rest in a LEAF go to `store`
            // and are flushed to disk without ever touching the counter, so
            // every leaf advertises 0 while its file holds all its points.
            // The converter itself only asserts the counter for inner nodes
            // (writeToDisk's append branch) and has the leaf-side check
            // commented out, which is the same admission in the other
            // direction. A node file is exactly pointCount × stride bytes
            // with no header, so the size is exact; it comes from the bulk
            // directory listing (indexOctree), not a stat per node.
            const int64_t binBytes = index.binSize.value(item.digits, 0);   // 0 if absent
            if (binBytes > 0 && binBytes % recordStride_ != 0)
                qWarning() << "Potree1: node file" << binPath << "is" << binBytes
                          << "bytes, not a multiple of the" << recordStride_
                          << "byte record stride";

            NodeDesc& nd = nodes_[static_cast<size_t>(item.nodeIdx)];
            nd.selfIdx    = item.nodeIdx;
            nd.level      = item.level;
            nd.pointCount = binBytes > 0
                ? static_cast<uint32_t>(binBytes / recordStride_) : 0u;
            nd.dataOffset = 0;   // unused: payload location is the node's own file
            nd.childMask  = 0;
            for (int c = 0; c < 8; ++c) nd.childIdx[c] = -1;
            for (int a = 0; a < 3; ++a) {
                nd.bmin[a] = static_cast<float>(item.aabbMin[a] - origin_[a]);
                nd.bmax[a] = static_cast<float>(item.aabbMax[a] - origin_[a]);
            }
            maxLevel_ = std::max(maxLevel_, item.level);

            nodeFile_[static_cast<size_t>(item.nodeIdx)] = binPath;
            nodeAabbMin_[static_cast<size_t>(item.nodeIdx) * 3 + 0] = item.aabbMin[0];
            nodeAabbMin_[static_cast<size_t>(item.nodeIdx) * 3 + 1] = item.aabbMin[1];
            nodeAabbMin_[static_cast<size_t>(item.nodeIdx) * 3 + 2] = item.aabbMin[2];

            const bool isBoundary = (item.level == chunk.level + hierarchyStepSize_);
            if (isBoundary) {
                // Follow the node's own chunk even when this record says it
                // has no children: PotreeConverter 1.7 can flush a boundary
                // node's record here before its children exist, leaving the
                // mask 0 while its own .hrc (written later) lists them —
                // seen on real scans, ~0.1% of the points. Potree's own
                // loader likewise fetches the .hrc of every boundary node it
                // opens. A leaf simply has no such file.
                PendingChunk next;
                next.digits = item.digits; next.nodeIdx = item.nodeIdx; next.level = item.level;
                next.announced = e.childMask != 0;
                for (int a = 0; a < 3; ++a) { next.aabbMin[a] = item.aabbMin[a]; next.aabbMax[a] = item.aabbMax[a]; }
                pending.push_back(next);
                continue;   // this chunk's buffer does not describe these children
            }

            for (int c = 0; c < 8; ++c) {
                if (!((e.childMask >> c) & 1)) continue;

                double cMin[3], cMax[3];
                childBox(item.aabbMin, item.aabbMax, c, cMin, cMax);

                const int childIdx = static_cast<int>(nodes_.size());
                nodes_.emplace_back();
                nodeFile_.emplace_back();
                nodeAabbMin_.resize(nodeAabbMin_.size() + 3, 0.0);

                // Re-index into nodes_ rather than reuse `nd`: emplace_back()
                // above may have reallocated the vector, which would leave
                // `nd` dangling.
                const int slot = remapChildSlot(c);
                nodes_[static_cast<size_t>(item.nodeIdx)].childIdx[slot] = childIdx;
                nodes_[static_cast<size_t>(item.nodeIdx)].childMask |=
                    static_cast<uint8_t>(1u << slot);

                QItem child; child.nodeIdx = childIdx; child.level = item.level + 1;
                child.digits = item.digits + QString::number(c);
                for (int a = 0; a < 3; ++a) { child.aabbMin[a] = cMin[a]; child.aabbMax[a] = cMax[a]; }
                queue.push_back(child);
            }
        }
    }
    if (!sawRoot) return fail("root hierarchy chunk was never processed");

    buildParentMap();
    path_ = path;

    // Sizing every node from its file (above) should reproduce cloud.js's
    // own total exactly; a mismatch means nodes were reached that the header
    // does not account for, or vice versa. The octree is the authority for
    // what is actually drawable — same convention as CopcCloud — so trust it
    // and say so.
    uint64_t hierPoints = 0;
    for (const NodeDesc& nd : nodes_) hierPoints += nd.pointCount;
    if (hierPoints != totalPoints_) {
        qInfo() << "Potree1: cloud.js claims" << totalPoints_
                << "points, node files account for" << hierPoints;
        totalPoints_ = hierPoints;
    }

    qInfo() << "Loaded Potree1:" << totalPoints_ << "pts," << nodes_.size()
            << "nodes, depth" << maxLevel_
            << ", record stride" << recordStride_ << "B"
            << ", rgb=" << (rgbOffset_ >= 0 ? "yes" : "no")
            << "from" << path;
    return true;
}

// ── decodeRecord ────────────────────────────────────────────────────────────

void Potree1Cloud::decodeRecord(const char* rec, int nodeIdx, Point3f& out) const
{
    int32_t rx, ry, rz;
    std::memcpy(&rx, rec + posOffset_ + 0, 4);
    std::memcpy(&ry, rec + posOffset_ + 4, 4);
    std::memcpy(&rz, rec + posOffset_ + 8, 4);

    const double* nMin = &nodeAabbMin_[static_cast<size_t>(nodeIdx) * 3];
    out.x = static_cast<float>(nMin[0] + rx * scale_ - origin_[0]);
    out.y = static_cast<float>(nMin[1] + ry * scale_ - origin_[1]);
    out.z = static_cast<float>(nMin[2] + rz * scale_ - origin_[2]);

    if (rgbOffset_ >= 0) {
        // RGBA is already stored as 8-bit R,G,B,A — no widening needed.
        out.r = static_cast<uint8_t>(rec[rgbOffset_ + 0]);
        out.g = static_cast<uint8_t>(rec[rgbOffset_ + 1]);
        out.b = static_cast<uint8_t>(rec[rgbOffset_ + 2]);
    } else {
        CloudReader::colorFromElevation((out.z - zmin_) / zrange_, out.r, out.g, out.b);
    }
    out.pad = 0;
}

// ── loadNodeData ────────────────────────────────────────────────────────────

bool Potree1Cloud::loadNodeData(int nodeIdx, std::vector<Point3f>& out) const
{
    const NodeDesc& nd = nodes_[static_cast<size_t>(nodeIdx)];
    out.resize(nd.pointCount);
    if (nd.pointCount == 0) return true;

    const auto tIo0 = std::chrono::steady_clock::now();
    QFile f(nodeFile_[static_cast<size_t>(nodeIdx)]);
    if (!f.open(QIODevice::ReadOnly)) return false;
    const QByteArray data = f.readAll();
    const auto tIo1 = std::chrono::steady_clock::now();

    const uint64_t need = static_cast<uint64_t>(nd.pointCount) * static_cast<uint64_t>(recordStride_);
    if (static_cast<uint64_t>(data.size()) < need) return false;

    for (uint32_t i = 0; i < nd.pointCount; ++i)
        decodeRecord(data.constData() + static_cast<size_t>(i) * recordStride_, nodeIdx, out[i]);

    const auto tEnd = std::chrono::steady_clock::now();
    const auto ns = [](auto a, auto b) {
        return static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(b - a).count());
    };

    auto& m = metrics_;
    m.nodeLoads.fetch_add(1, std::memory_order_relaxed);
    m.pointsDelivered.fetch_add(nd.pointCount, std::memory_order_relaxed);
    m.storageBytesRead.fetch_add(need, std::memory_order_relaxed);
    m.pointBytesDelivered.fetch_add(
        static_cast<uint64_t>(nd.pointCount) * sizeof(Point3f), std::memory_order_relaxed);
    m.ioNanos.fetch_add(ns(tIo0, tIo1), std::memory_order_relaxed);
    m.decodeNanos.fetch_add(ns(tIo1, tEnd), std::memory_order_relaxed);
    return true;
}

// ── storageBytes / formatDetails ────────────────────────────────────────────

uint64_t Potree1Cloud::storageBytes() const
{
    // Every node file is exactly pointCount * recordStride_ bytes (no
    // per-file header), so this is exact without a directory walk. The
    // small .hrc index files are not counted.
    uint64_t total = 0;
    for (const NodeDesc& nd : nodes_)
        total += static_cast<uint64_t>(nd.pointCount) * static_cast<uint64_t>(recordStride_);
    return total;
}

QString Potree1Cloud::formatDetails() const
{
    return QString("Potree 1.x (legacy) · %1 B/pt record · %2 nodes · depth %3 · "
                   "step %4 · rgb %5 · %6 node files")
        .arg(recordStride_)
        .arg(nodes_.size())
        .arg(maxLevel_)
        .arg(hierarchyStepSize_)
        .arg(rgbOffset_ >= 0 ? "yes" : "no")
        .arg(nodes_.size());
}
