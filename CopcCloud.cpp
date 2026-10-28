#include "CopcCloud.h"
#include "CloudReader.h"     // rgb16to8 / colorFromElevation / rgbRecordOffset

#include <lazperf/header.hpp>
#include <lazperf/vlr.hpp>
#include <lazperf/lazperf.hpp>

#include <QDebug>
#include <QFileInfo>
#include <algorithm>
#include <chrono>
#include <cstring>
#include <deque>
#include <fstream>
#include <unordered_map>
#include <vector>

namespace {

// ── VoxelKey ────────────────────────────────────────────────────────────────
//   COPC addresses octree nodes by (level, x, y, z) rather than by index: at
//   level d the root cube is cut into 2^d per axis, and (x,y,z) is the cell.
//   The hierarchy is a flat list of these, so building the NodeDesc child
//   links means looking each of the eight possible children up by key.
struct VoxelKey {
    int32_t level = 0, x = 0, y = 0, z = 0;
    bool operator==(const VoxelKey& o) const {
        return level == o.level && x == o.x && y == o.y && z == o.z;
    }
};

struct VoxelKeyHash {
    size_t operator()(const VoxelKey& k) const noexcept {
        // 64-bit mix (splitmix64 finaliser) folded over the four fields; the
        // coordinates of neighbouring nodes differ by 1, so a cheap shift-xor
        // hash would cluster badly.
        auto mix = [](uint64_t v) {
            v ^= v >> 30; v *= 0xbf58476d1ce4e5b9ULL;
            v ^= v >> 27; v *= 0x94d049bb133111ebULL;
            return v ^ (v >> 31);
        };
        uint64_t h = mix(static_cast<uint32_t>(k.level));
        h = mix(h ^ static_cast<uint32_t>(k.x));
        h = mix(h ^ static_cast<uint32_t>(k.y));
        h = mix(h ^ static_cast<uint32_t>(k.z));
        return static_cast<size_t>(h);
    }
};

// One 32-byte record of a COPC hierarchy page.
struct HierEntry {
    uint64_t offset     = 0;
    int32_t  byteSize   = 0;
    int32_t  pointCount = 0;   // -1 → this entry points at a child page
};

constexpr size_t kHierEntrySize = 32;

// Slack appended when a chunk is read into a private buffer: the LASzip
// arithmetic decoder primes itself by reading a few bytes beyond the data it
// strictly needs, and would otherwise run off the end of the last chunk.
constexpr size_t kDecoderSlack = 64;

// Locates the COPC info VLR. The spec fixes it as the first VLR, immediately
// after the 375-byte LAS 1.4 header, but scanning is barely more expensive and
// survives files that merely bend the rule.
bool findCopcInfo(std::ifstream& f, const lazperf::header14& h,
                  lazperf::copc_info_vlr& out)
{
    f.seekg(static_cast<std::streamoff>(h.header_size));
    for (uint32_t i = 0; i < h.vlr_count; ++i) {
        lazperf::vlr_header vh;
        vh.read(f);
        if (!f) return false;

        // user_id is a fixed 16-byte field; compare only the meaningful prefix
        // so trailing padding (spaces or NULs, writers differ) never matters.
        if (vh.user_id.compare(0, 4, "copc") == 0 && vh.record_id == 1) {
            out.read(f);
            return static_cast<bool>(f);
        }
        f.seekg(static_cast<std::streamoff>(vh.data_length), std::ios::cur);
    }
    return false;
}

} // namespace

// ── isCopcFile ──────────────────────────────────────────────────────────────

bool CopcCloud::isCopcFile(const QString& path)
{
    // Sniffing runs against arbitrary user files, including ones that merely
    // start with plausible bytes, so a parse error here is an ordinary "no"
    // rather than an exception the caller should have to handle.
    try {
        std::ifstream f(path.toStdString(), std::ios::binary);
        if (!f) return false;

        lazperf::header14 h;
        h.read(f);
        if (!f) return false;
        if (std::strncmp(h.magic, "LASF", 4) != 0) return false;
        if (h.version.major != 1 || h.version.minor != 4) return false;
        if (!h.compressed()) return false;          // COPC is always LAZ

        lazperf::copc_info_vlr info;
        return findCopcInfo(f, h, info);
    } catch (const std::exception&) {
        return false;
    }
}

// ── load ────────────────────────────────────────────────────────────────────

bool CopcCloud::load(const QString& path, QString* error)
{
    // laz-perf reports malformed structures by throwing. A bad file is a
    // routine outcome for a viewer, not a crash, so it is converted into the
    // same false/`error` result as every other failure below.
    try {
        return loadImpl(path, error);
    } catch (const std::exception& e) {
        nodes_.clear();
        parentOf_.clear();
        chunks_.clear();
        mapping_.unmap();
        if (error) *error = QString("malformed COPC file: %1").arg(e.what());
        return false;
    }
}

bool CopcCloud::loadImpl(const QString& path, QString* error)
{
    auto fail = [&](const QString& msg) {
        if (error) *error = msg;
        qWarning() << "COPC:" << msg;
        return false;
    };

    nodes_.clear();
    parentOf_.clear();
    chunks_.clear();
    mapping_.unmap();
    metrics_.reset();
    maxLevel_          = 0;
    compressedPayload_ = 0;
    totalPoints_       = 0;

    const uint64_t fileBytes = QFileInfo(path).exists()
        ? static_cast<uint64_t>(QFileInfo(path).size()) : 0;

    std::ifstream f(path.toStdString(), std::ios::binary);
    if (!f) return fail("cannot open " + path);

    // ── LAS 1.4 public header ────────────────────────────────────────────────
    lazperf::header14 h;
    h.read(f);
    if (!f)                                   return fail("truncated LAS header");
    if (std::strncmp(h.magic, "LASF", 4) != 0) return fail("not a LAS file");
    if (h.version.major != 1 || h.version.minor != 4)
        return fail(QString("COPC requires LAS 1.4, found %1.%2")
                        .arg(h.version.major).arg(h.version.minor));
    if (!h.compressed())
        return fail("file is not LAZ-compressed; COPC always is");

    pointFormat_ = h.pointFormat();
    ebCount_     = h.ebCount();
    recordLen_   = h.point_record_length;

    switch (pointFormat_) {
        case 0: case 1: case 2: case 3:
        case 6: case 7: case 8: break;
        default:
            return fail(QString("unsupported LAS point format %1 "
                                "(LASzip handles 0-3 and 6-8)").arg(pointFormat_));
    }
    if (ebCount_ < 0 || recordLen_ < 20)
        return fail(QString("implausible point record length %1").arg(recordLen_));

    // ── COPC info VLR: the octree's root cube ────────────────────────────────
    lazperf::copc_info_vlr info;
    if (!findCopcInfo(f, h, info))
        return fail("no COPC info VLR — this is a plain LAZ file, not COPC.\n"
                    "Import it instead: it will be converted to .ooc.");
    if (info.halfsize <= 0.0)
        return fail("COPC info VLR has a degenerate root cube");
    spacing_ = info.spacing;

    // ── Coordinate frame ─────────────────────────────────────────────────────
    // Same convention as CloudReader's LAS path: shift by the bbox centre
    // before narrowing to float32, so survey-grid easting values (~500 000 m)
    // keep millimetre resolution. An .ooc built from the same source therefore
    // lands in an identical local frame, which is what lets the two backends be
    // compared (and a saved point mask be reused) without a coordinate fixup.
    scale_[0] = h.scale.x;  scale_[1] = h.scale.y;  scale_[2] = h.scale.z;
    offset_[0] = h.offset.x; offset_[1] = h.offset.y; offset_[2] = h.offset.z;
    origin_[0] = (h.minx + h.maxx) * 0.5;
    origin_[1] = (h.miny + h.maxy) * 0.5;
    origin_[2] = (h.minz + h.maxz) * 0.5;

    bmin_[0] = static_cast<float>(h.minx - origin_[0]);
    bmin_[1] = static_cast<float>(h.miny - origin_[1]);
    bmin_[2] = static_cast<float>(h.minz - origin_[2]);
    bmax_[0] = static_cast<float>(h.maxx - origin_[0]);
    bmax_[1] = static_cast<float>(h.maxy - origin_[1]);
    bmax_[2] = static_cast<float>(h.maxz - origin_[2]);
    zmin_    = bmin_[2];
    zrange_  = std::max(1e-6f, bmax_[2] - bmin_[2]);

    totalPoints_ = h.point_count_14 ? h.point_count_14 : h.point_count;

    rgbOffset_ = CloudReader::rgbRecordOffset(static_cast<uint8_t>(pointFormat_));
    if (rgbOffset_ >= 0 && static_cast<size_t>(rgbOffset_) + 6 > recordLen_)
        rgbOffset_ = -1;   // record too short to actually hold the colour

    // ── Hierarchy pages ──────────────────────────────────────────────────────
    //   A page is a flat array of 32-byte entries. An entry whose pointCount is
    //   -1 is not a node: it delegates that subtree to another page, which is
    //   how a writer keeps the hierarchy incrementally loadable. Here the whole
    //   thing is walked eagerly — it is metadata only (32 bytes per node, so a
    //   few MB even for a billion-point file) and the viewer needs the complete
    //   topology up front to run LOD selection.
    std::unordered_map<VoxelKey, HierEntry, VoxelKeyHash> hier;
    std::vector<std::pair<uint64_t, uint64_t>> pending{
        {info.root_hier_offset, info.root_hier_size}};
    std::vector<uint64_t> visitedPages;

    while (!pending.empty()) {
        auto [pgOff, pgSize] = pending.back();
        pending.pop_back();

        // Bound the page against the file itself before allocating for it: a
        // corrupt or hostile length field would otherwise ask for an arbitrary
        // allocation on the strength of 8 bytes nobody has validated.
        if (pgSize == 0 || pgSize % kHierEntrySize != 0 ||
            (fileBytes && (pgOff >= fileBytes || pgSize > fileBytes - pgOff)))
            return fail(QString("hierarchy page at %1 has invalid size %2")
                            .arg(pgOff).arg(pgSize));
        // Cycles would otherwise loop forever on a corrupt file.
        if (std::find(visitedPages.begin(), visitedPages.end(), pgOff)
                != visitedPages.end())
            continue;
        visitedPages.push_back(pgOff);

        std::vector<char> page(pgSize);
        f.seekg(static_cast<std::streamoff>(pgOff));
        f.read(page.data(), static_cast<std::streamsize>(pgSize));
        if (static_cast<uint64_t>(f.gcount()) != pgSize)
            return fail("truncated hierarchy page");

        for (size_t p = 0; p + kHierEntrySize <= pgSize; p += kHierEntrySize) {
            const char* e = page.data() + p;
            VoxelKey  k;
            HierEntry ent;
            std::memcpy(&k.level,        e +  0, 4);
            std::memcpy(&k.x,            e +  4, 4);
            std::memcpy(&k.y,            e +  8, 4);
            std::memcpy(&k.z,            e + 12, 4);
            std::memcpy(&ent.offset,     e + 16, 8);
            std::memcpy(&ent.byteSize,   e + 24, 4);
            std::memcpy(&ent.pointCount, e + 28, 4);

            if (ent.pointCount < 0) {
                // Reference to a sub-page; the node itself is described there.
                if (ent.byteSize > 0)
                    pending.emplace_back(ent.offset,
                                         static_cast<uint64_t>(ent.byteSize));
                continue;
            }
            // Reject implausible entries rather than trusting them: level is
            // about to be used as a shift width (so >31 would be undefined
            // behaviour) and byteSize as an unsigned length. A real COPC file
            // never goes past level ~21, where the root cube is already split
            // into two million cells per axis.
            if (k.level < 0 || k.level > 30 ||
                k.x < 0 || k.y < 0 || k.z < 0 || ent.byteSize < 0)
                continue;
            hier[k] = ent;
        }
    }

    if (hier.empty())
        return fail("COPC hierarchy is empty");

    const VoxelKey rootKey{0, 0, 0, 0};
    if (hier.find(rootKey) == hier.end())
        return fail("COPC hierarchy has no root node");

    // ── Translate the hierarchy into NodeDesc ────────────────────────────────
    //   Breadth-first from the root so that node 0 is the root, which is what
    //   LodManager assumes when it starts a traversal.
    std::unordered_map<VoxelKey, int, VoxelKeyHash> indexOf;
    std::deque<VoxelKey> queue;

    auto claim = [&](const VoxelKey& k) {
        int idx = static_cast<int>(nodes_.size());
        indexOf[k] = idx;
        nodes_.emplace_back();
        chunks_.emplace_back();
        queue.push_back(k);
        return idx;
    };
    claim(rootKey);

    const double cubeMin[3] = {info.center_x - info.halfsize,
                               info.center_y - info.halfsize,
                               info.center_z - info.halfsize};
    const double cubeSize = info.halfsize * 2.0;

    uint64_t hierPoints = 0;
    while (!queue.empty()) {
        const VoxelKey k = queue.front();
        queue.pop_front();
        const int  idx = indexOf[k];
        const auto ent = hier[k];

        NodeDesc& nd = nodes_[static_cast<size_t>(idx)];
        nd.dataOffset = ent.offset;
        nd.pointCount = static_cast<uint32_t>(ent.pointCount);
        nd.level      = k.level;
        nd.selfIdx    = idx;
        nd.childMask  = 0;
        for (int c = 0; c < 8; ++c) nd.childIdx[c] = -1;

        // Node cube from its key: level d splits the root cube 2^d per axis.
        const double side = cubeSize / static_cast<double>(1ull << k.level);
        const double lo[3] = {cubeMin[0] + k.x * side,
                              cubeMin[1] + k.y * side,
                              cubeMin[2] + k.z * side};
        for (int a = 0; a < 3; ++a) {
            nd.bmin[a] = static_cast<float>(lo[a] - origin_[a]);
            nd.bmax[a] = static_cast<float>(lo[a] + side - origin_[a]);
        }

        chunks_[static_cast<size_t>(idx)] =
            Chunk{ent.offset, static_cast<uint32_t>(ent.byteSize),
                  static_cast<uint32_t>(ent.pointCount)};
        compressedPayload_ += static_cast<uint64_t>(ent.byteSize);
        hierPoints         += static_cast<uint64_t>(ent.pointCount);
        maxLevel_ = std::max(maxLevel_, k.level);

        // Children: octant c packs (x,y,z) sub-cell bits as x | y<<1 | z<<2.
        for (int c = 0; c < 8; ++c) {
            const VoxelKey ck{k.level + 1,
                              k.x * 2 + ((c >> 0) & 1),
                              k.y * 2 + ((c >> 1) & 1),
                              k.z * 2 + ((c >> 2) & 1)};
            if (hier.find(ck) == hier.end()) continue;

            auto it = indexOf.find(ck);
            const int cidx = (it != indexOf.end()) ? it->second : claim(ck);
            // nodes_ may have reallocated inside claim(); re-fetch by index.
            nodes_[static_cast<size_t>(idx)].childIdx[c] = cidx;
            nodes_[static_cast<size_t>(idx)].childMask |= static_cast<uint8_t>(1u << c);
        }
    }

    // Every hierarchy entry should be reachable from the root: COPC requires a
    // node's parent to exist. Anything left over is a node the viewer will
    // never draw, so say so rather than silently losing points.
    if (nodes_.size() != hier.size())
        qWarning() << "COPC:" << (hier.size() - nodes_.size())
                   << "hierarchy entries are not reachable from the root "
                      "and were ignored";

    buildParentMap();
    path_ = path;

    // Map the file so chunk fetches come out of the page cache instead of
    // costing a seek + read syscall each — the same footing OOC1 runs on.
    if (!mapping_.map(path))
        qWarning() << "COPC: mmap failed, falling back to per-call file I/O";

    if (hierPoints != totalPoints_) {
        // Not fatal: some writers report the header count differently (e.g.
        // excluding withheld points). The hierarchy is the authority for what
        // is actually drawable, so trust it and say so.
        qInfo() << "COPC: header claims" << totalPoints_
                << "points, hierarchy accounts for" << hierPoints;
        totalPoints_ = hierPoints;
    }

    qInfo() << "Loaded COPC:" << totalPoints_ << "pts," << nodes_.size()
            << "nodes, depth" << maxLevel_
            << ", hierarchy pages" << visitedPages.size()
            << ", point format" << pointFormat_
            << ", mmap=" << (mapping_.valid() ? "yes" : "no")
            << "from" << path;
    return true;
}

// ── readRaw ─────────────────────────────────────────────────────────────────

bool CopcCloud::readRaw(uint64_t off, size_t len,
                        std::vector<unsigned char>& buf) const
{
    std::ifstream f(path_.toStdString(), std::ios::binary);
    if (!f) return false;
    buf.assign(len, 0);
    f.seekg(static_cast<std::streamoff>(off));
    f.read(reinterpret_cast<char*>(buf.data()), static_cast<std::streamsize>(len));
    // A short read at EOF is expected for the last chunk (see kDecoderSlack)
    // and harmless: the tail stays zero-filled and is never part of a point.
    return f.gcount() > 0;
}

// ── decodeRecord ────────────────────────────────────────────────────────────
//   Raw LAS point record → runtime Point3f. Mirrors CloudReader::readLas so a
//   cloud looks identical whichever backend served it.

void CopcCloud::decodeRecord(const char* rec, Point3f& out) const
{
    int32_t rx, ry, rz;
    std::memcpy(&rx, rec + 0, 4);
    std::memcpy(&ry, rec + 4, 4);
    std::memcpy(&rz, rec + 8, 4);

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
        CloudReader::colorFromElevation((out.z - zmin_) / zrange_,
                                        out.r, out.g, out.b);
    }
    out.pad = 0;
}

// ── loadNodeData ────────────────────────────────────────────────────────────
//   Thread-safe: every call builds its own decompressor over immutable state.
//
//   Two measured stages:
//     I/O     obtaining the node's compressed bytes. With the file mapped this
//             is a pointer, so the cost shows up as page faults inside the
//             decode loop rather than here; ioNanos + decodeNanos is the
//             figure to compare against OOC1, not either half alone.
//     decode  LASzip entropy decoding plus the scale/offset + colour pass.
//             This is the work OOC1 pays once at import and COPC pays on every
//             visit — the whole substance of the trade-off.

void CopcCloud::prefetchNode(int nodeIdx) const
{
    const Chunk& c = chunks_[static_cast<size_t>(nodeIdx)];
    mapping_.prefetch(c.offset, c.byteSize);
}

bool CopcCloud::loadNodeData(int nodeIdx, std::vector<Point3f>& out) const
{
    const Chunk& c = chunks_[static_cast<size_t>(nodeIdx)];
    out.resize(c.pointCount);
    if (c.pointCount == 0) return true;
    if (c.byteSize == 0)   return false;

    const auto tIo0 = std::chrono::steady_clock::now();

    const unsigned char*       src   = nullptr;
    size_t                     avail = 0;
    std::vector<unsigned char> owned;      // used only when mmap is unavailable

    if (mapping_.valid()) {
        if (c.offset >= mapping_.size()) return false;
        src   = reinterpret_cast<const unsigned char*>(mapping_.data()) + c.offset;
        avail = mapping_.size() - c.offset;
    } else {
        if (!readRaw(c.offset, c.byteSize + kDecoderSlack, owned)) return false;
        src   = owned.data();
        avail = owned.size();
    }

    const auto tIo1 = std::chrono::steady_clock::now();

    // Feed the decoder from the chunk, zero-filling anything it reads past the
    // end (the arithmetic coder primes a few bytes beyond the payload).
    size_t cursor = 0;
    auto pull = [src, avail, &cursor](unsigned char* dst, size_t n) {
        const size_t got = (cursor < avail) ? std::min(n, avail - cursor) : 0;
        if (got) std::memcpy(dst, src + cursor, got);
        if (got < n) std::memset(dst + got, 0, n - got);
        cursor += got;
    };

    auto decomp = lazperf::build_las_decompressor(
        pull, pointFormat_, static_cast<size_t>(ebCount_));
    if (!decomp) return false;

    std::vector<char> rec(recordLen_);
    for (uint32_t i = 0; i < c.pointCount; ++i) {
        decomp->decompress(rec.data());
        decodeRecord(rec.data(), out[i]);
    }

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
        static_cast<uint64_t>(c.pointCount) * sizeof(Point3f),
        std::memory_order_relaxed);
    m.ioNanos.fetch_add(ns(tIo0, tIo1), std::memory_order_relaxed);
    m.decodeNanos.fetch_add(ns(tIo1, tEnd), std::memory_order_relaxed);
    return true;
}

// ── storageBytes / formatDetails ────────────────────────────────────────────

uint64_t CopcCloud::storageBytes() const
{
    if (mapping_.valid()) return mapping_.size();
    QFileInfo fi(path_);
    return fi.exists() ? static_cast<uint64_t>(fi.size()) : 0;
}

QString CopcCloud::formatDetails() const
{
    const double bpp = totalPoints_
        ? static_cast<double>(compressedPayload_) / static_cast<double>(totalPoints_)
        : 0.0;
    return QString("COPC/LAZ 1.4 · PDRF %1%2 · %3 nodes · depth %4 · "
                   "spacing %5 · %6 B/pt compressed · mmap %7")
        .arg(pointFormat_)
        .arg(ebCount_ ? QString(" +%1 eb").arg(ebCount_) : QString())
        .arg(nodes_.size())
        .arg(maxLevel_)
        .arg(spacing_, 0, 'g', 4)
        .arg(bpp, 0, 'f', 2)
        .arg(mapping_.valid() ? "yes" : "no");
}
