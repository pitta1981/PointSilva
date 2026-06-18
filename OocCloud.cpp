#include "OocCloud.h"
#include <QDebug>
#include <QTemporaryDir>
#include <QFileInfo>
#include <algorithm>
#include <array>
#include <atomic>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <numeric>
#include <sys/mman.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>

#if defined(_OPENMP)
#include <omp.h>
#endif

// ── Destructor ───────────────────────────────────────────────────────────────

OocCloud::~OocCloud()
{
    if (mappedFile_)
        munmap(mappedFile_, mappedSize_);
}

// ── Helpers ──────────────────────────────────────────────────────────────────

// Distribution-INDEPENDENT upper bound on the number of octree nodes produced
// by buildNode() for `nPts` points starting at tree level `startLevel`.
//
// Two valid upper bounds are combined (their minimum is still an upper bound):
//
//  1. Consumption bound.  Every internal node permanently consumes exactly
//     INTERNAL_MAX distinct points as its subsample (internal nodes have
//     count > LEAF_MAX > INTERNAL_MAX, so the subsample always fills).  A point
//     belongs to exactly one node, hence  #internal ≤ nPts / INTERNAL_MAX.
//     Every node has ≤ 8 children, so  #total ≤ 8·#internal + 1.
//     ⇒  total ≤ 8·(nPts / INTERNAL_MAX) + 1.   Holds for ANY distribution.
//
//  2. Structural bound.  A full octree from startLevel..MAX_LEVEL:  Σ 8^k.
//     Tighter than (1) only for small nPts.
//
// NOTE: an earlier version summed 8^k until nPts/8^k ≤ LEAF_MAX. That is only
// correct for a *uniform* distribution — clustered data drives some nodes
// deeper than the uniform estimate and can exceed it, which corrupted the
// pre-allocated node block ("Node count exceeded estimate"). The consumption
// bound above is immune to clustering.
static uint64_t treeNodeBound(int64_t nPts, int startLevel)
{
    if (nPts <= 0) return 0;

    // (2) structural cap — perfect octree startLevel..MAX_LEVEL
    uint64_t geo = 0, levelNodes = 1;
    for (int lv = startLevel; lv <= MAX_LEVEL; ++lv) {
        geo += levelNodes;
        if (levelNodes > UINT64_MAX / 8) { geo = UINT64_MAX; break; }
        levelNodes *= 8;
    }

    // (1) consumption cap — 8·⌈nPts/INTERNAL_MAX⌉ + 1, with a small safety margin
    uint64_t cons = 8ull * (static_cast<uint64_t>(nPts) / INTERNAL_MAX + 1) + 8;

    return std::min(geo, cons);
}

static int allocNode(std::vector<NodeDesc>& nodes) {
    int idx = static_cast<int>(nodes.size());
    NodeDesc nd{};
    nd.selfIdx = idx;
    nd.childMask = 0;
    std::fill(std::begin(nd.childIdx), std::end(nd.childIdx), -1);
    nodes.push_back(nd);
    return idx;
}

// ── OocCloud::buildNode ──────────────────────────────────────────────────────
//   Recursive DFS octree builder.
//
//   Key design decisions vs. previous version:
//   1. Node point data is written to outFile_ immediately and the vector freed,
//      so peak RAM ≈ 1× input array (not 2×).
//   2. The octant partition uses counting sort on the SAME vector (one alloc,
//      one pass) instead of 8 separate push_back loops (two passes, 8 allocs).
//   3. shrink_to_fit() calls are removed — they force realloc for no gain.

bool OocCloud::buildNode(std::vector<Point3f>& pts,
                          const float bmin[3], const float bmax[3],
                          int level, int selfIdx)
{
    std::memcpy(nodes_[selfIdx].bmin, bmin, 12);
    std::memcpy(nodes_[selfIdx].bmax, bmax, 12);
    nodes_[selfIdx].level = level;

    const int64_t count = static_cast<int64_t>(pts.size());
    bool isLeaf = (count <= LEAF_MAX || level >= MAX_LEVEL);

    auto writePoints = [&](std::vector<Point3f>& data) -> bool {
        const auto bytes = static_cast<std::streamsize>(data.size() * sizeof(Point3f));
        {
            std::lock_guard<std::mutex> ioLock(buildIoMutex_);
            nodes_[selfIdx].dataOffset  = buildWriteOffset_;
            nodes_[selfIdx].pointCount  = static_cast<uint32_t>(data.size());
            outFile_->write(reinterpret_cast<const char*>(data.data()), bytes);
            if (!outFile_->good()) return false;
            buildWriteOffset_ += static_cast<uint64_t>(bytes);
        }
        data.clear();
        return true;
    };

    if (isLeaf) {
        return writePoints(pts);
    }

    // ── Extract subsample (every stride-th point) ────────────────────────────
    // Build myPts and remaining in a single pass; remaining is written back
    // into pts using move-semantics (avoids a second allocation).
    int stride = std::max(1, static_cast<int>(count / INTERNAL_MAX));

    std::vector<Point3f> myPts;
    myPts.reserve(INTERNAL_MAX);
    std::vector<Point3f> remaining;
    remaining.reserve(static_cast<size_t>(count - INTERNAL_MAX));

    for (int64_t i = 0; i < count; ++i) {
        if (i % stride == 0 && static_cast<int>(myPts.size()) < INTERNAL_MAX)
            myPts.push_back(std::move(pts[i]));
        else
            remaining.push_back(std::move(pts[i]));
    }
    // Release both size and capacity so the next allocation (sorted) doesn't
    // have to compete for RAM with the now-dead input array.
    { std::vector<Point3f> dead; dead.swap(pts); }

    // Write this internal node's subsample immediately
    if (!writePoints(myPts)) return false;

    // ── Partition remaining by octant using counting sort (O(N), 1 alloc) ───
    float cx = (bmin[0] + bmax[0]) * 0.5f;
    float cy = (bmin[1] + bmax[1]) * 0.5f;
    float cz = (bmin[2] + bmax[2]) * 0.5f;

    auto octKey = [cx, cy, cz](const Point3f& p) -> int {
        return ((p.x >= cx) ? 1 : 0)
             | ((p.y >= cy) ? 2 : 0)
             | ((p.z >= cz) ? 4 : 0);
    };

    // Count points per octant. Parallel path keeps per-thread histograms and
    // merges them deterministically.
    // All point counts / offsets / split indices are int64_t: a node can hold
    // billions of points, and the work-split term (n * tid) would overflow a
    // 32-bit int once n × threadCount exceeds 2^31 (e.g. 67M pts × 32 threads).
    int64_t counts[8] = {};
#if defined(_OPENMP)
    const bool useParallelPartition = (!omp_in_parallel() && remaining.size() >= 100000);
    int threadCount = 1;
    std::vector<std::array<int64_t, 8>> localCounts;
    if (!remaining.empty() && useParallelPartition) {
        const int maxThreads = std::max(1, omp_get_max_threads());
        localCounts.assign(static_cast<size_t>(maxThreads), std::array<int64_t, 8>{});

#pragma omp parallel
        {
            const int tid = omp_get_thread_num();

#pragma omp single
            threadCount = omp_get_num_threads();

            auto& local = localCounts[static_cast<size_t>(tid)];
            local.fill(0);

            const int64_t n     = static_cast<int64_t>(remaining.size());
            const int64_t start = (n * tid) / threadCount;
            const int64_t end   = (n * (tid + 1)) / threadCount;
            for (int64_t idx = start; idx < end; ++idx)
                ++local[octKey(remaining[static_cast<size_t>(idx)])];
        }

        for (int t = 0; t < threadCount; ++t)
            for (int i = 0; i < 8; ++i)
                counts[i] += localCounts[static_cast<size_t>(t)][i];
    } else {
        for (const auto& p : remaining) ++counts[octKey(p)];
    }
#else
    for (const auto& p : remaining) ++counts[octKey(p)];
#endif

    // Prefix-sum → starting offsets
    int64_t offsets[8]; offsets[0] = 0;
    for (int i = 1; i < 8; ++i) offsets[i] = offsets[i-1] + counts[i-1];

    // Scatter into sorted array
    std::vector<Point3f> sorted(remaining.size());
#if defined(_OPENMP)
    if (!remaining.empty()) {
        if (useParallelPartition && threadCount > 1) {
            std::vector<std::array<int64_t, 8>> threadOffsets(static_cast<size_t>(threadCount), std::array<int64_t, 8>{});
            for (int oct = 0; oct < 8; ++oct) {
                int64_t acc = offsets[oct];
                for (int t = 0; t < threadCount; ++t) {
                    threadOffsets[static_cast<size_t>(t)][oct] = acc;
                    acc += localCounts[static_cast<size_t>(t)][oct];
                }
            }

#pragma omp parallel num_threads(threadCount)
            {
                const int tid = omp_get_thread_num();
                auto pos = threadOffsets[static_cast<size_t>(tid)];
                const int64_t n     = static_cast<int64_t>(remaining.size());
                const int64_t start = (n * tid) / threadCount;
                const int64_t end   = (n * (tid + 1)) / threadCount;
                for (int64_t idx = start; idx < end; ++idx) {
                    auto& p = remaining[static_cast<size_t>(idx)];
                    const int key = octKey(p);
                    sorted[static_cast<size_t>(pos[key]++)] = std::move(p);
                }
            }
        } else {
            int64_t pos[8]; std::copy(offsets, offsets + 8, pos);
            for (auto& p : remaining) sorted[static_cast<size_t>(pos[octKey(p)]++)] = std::move(p);
        }
    }
#else
    {
        int64_t pos[8]; std::copy(offsets, offsets + 8, pos);
        for (auto& p : remaining) sorted[static_cast<size_t>(pos[octKey(p)]++)] = std::move(p);
    }
#endif
    remaining.clear();

    // ── Recurse into non-empty octants ───────────────────────────────────────
    struct ChildWork {
        int idx = -1;
        std::array<float, 3> bmin{};
        std::array<float, 3> bmax{};
        std::vector<Point3f> pts;
    };

    std::vector<ChildWork> children;
    children.reserve(8);

    for (int i = 0; i < 8; ++i) {
        if (counts[i] == 0) continue;

        ChildWork child;
        child.bmin[0] = (i & 1) ? cx : bmin[0];  child.bmax[0] = (i & 1) ? bmax[0] : cx;
        child.bmin[1] = (i & 2) ? cy : bmin[1];  child.bmax[1] = (i & 2) ? bmax[1] : cy;
        child.bmin[2] = (i & 4) ? cz : bmin[2];  child.bmax[2] = (i & 4) ? bmax[2] : cz;

        child.pts = std::vector<Point3f>(
            std::make_move_iterator(sorted.begin() + offsets[i]),
            std::make_move_iterator(sorted.begin() + offsets[i] + counts[i]));

        {
            std::lock_guard<std::mutex> nodesLock(buildNodesMutex_);
            child.idx = allocNode(nodes_);
        }
        nodes_[selfIdx].childIdx[i] = child.idx;
        nodes_[selfIdx].childMask  |= static_cast<uint8_t>(1 << i);

        children.push_back(std::move(child));
    }

#if defined(_OPENMP)
    const bool runParallelChildren = (level == 0 && children.size() > 1 && !omp_in_parallel());
    if (runParallelChildren) {
        std::atomic<bool> ok{true};
#pragma omp parallel for schedule(dynamic)
        for (int c = 0; c < static_cast<int>(children.size()); ++c) {
            if (!ok.load(std::memory_order_relaxed)) continue;
            auto& child = children[static_cast<size_t>(c)];
            if (!buildNode(child.pts, child.bmin.data(), child.bmax.data(), level + 1, child.idx))
                ok.store(false, std::memory_order_relaxed);
        }
        return ok.load(std::memory_order_relaxed);
    }
#endif

    for (auto& child : children)
        if (!buildNode(child.pts, child.bmin.data(), child.bmax.data(), level + 1, child.idx))
            return false;

    return true;
}

// ── OocCloud::build ──────────────────────────────────────────────────────────
//
//   File layout:
//     [OocHeader]
//     [nodeCount × NodeDesc]        ← written TWICE: placeholder then real
//     [64-byte alignment padding]
//     [point data — written node by node during recursion]
//
//   Using a two-seek approach: write placeholder header+nodes, fill in point
//   data during recursion, then seek back and overwrite with real metadata.
//   This keeps the file layout simple and avoids pre-computing node count.

bool OocCloud::build(const QString& outPath, std::vector<Point3f> pts)
{
    if (pts.empty()) { qWarning() << "OocCloud::build: empty point set"; return false; }

    // ── Compute global AABB ──────────────────────────────────────────────────
    float bmin[3] = {pts[0].x, pts[0].y, pts[0].z};
    float bmax[3] = {pts[0].x, pts[0].y, pts[0].z};

#if defined(_OPENMP)
    if (pts.size() >= 200000) {
        const int maxThreads = std::max(1, omp_get_max_threads());
        std::vector<std::array<float, 3>> tMin(static_cast<size_t>(maxThreads), {
            std::numeric_limits<float>::infinity(),
            std::numeric_limits<float>::infinity(),
            std::numeric_limits<float>::infinity()
        });
        std::vector<std::array<float, 3>> tMax(static_cast<size_t>(maxThreads), {
            -std::numeric_limits<float>::infinity(),
            -std::numeric_limits<float>::infinity(),
            -std::numeric_limits<float>::infinity()
        });

#pragma omp parallel
        {
            const int tid = omp_get_thread_num();
            const int nth = omp_get_num_threads();
            const int64_t n     = static_cast<int64_t>(pts.size());
            const int64_t start = (n * tid) / nth;
            const int64_t end   = (n * (tid + 1)) / nth;

            auto& lmin = tMin[static_cast<size_t>(tid)];
            auto& lmax = tMax[static_cast<size_t>(tid)];

            for (int64_t i = start; i < end; ++i) {
                const auto& p = pts[static_cast<size_t>(i)];
                lmin[0] = std::min(lmin[0], p.x); lmax[0] = std::max(lmax[0], p.x);
                lmin[1] = std::min(lmin[1], p.y); lmax[1] = std::max(lmax[1], p.y);
                lmin[2] = std::min(lmin[2], p.z); lmax[2] = std::max(lmax[2], p.z);
            }
        }

        for (int t = 0; t < maxThreads; ++t) {
            const auto& lmin = tMin[static_cast<size_t>(t)];
            const auto& lmax = tMax[static_cast<size_t>(t)];
            bmin[0] = std::min(bmin[0], lmin[0]); bmax[0] = std::max(bmax[0], lmax[0]);
            bmin[1] = std::min(bmin[1], lmin[1]); bmax[1] = std::max(bmax[1], lmax[1]);
            bmin[2] = std::min(bmin[2], lmin[2]); bmax[2] = std::max(bmax[2], lmax[2]);
        }
    } else {
        for (const auto& p : pts) {
            bmin[0] = std::min(bmin[0], p.x); bmax[0] = std::max(bmax[0], p.x);
            bmin[1] = std::min(bmin[1], p.y); bmax[1] = std::max(bmax[1], p.y);
            bmin[2] = std::min(bmin[2], p.z); bmax[2] = std::max(bmax[2], p.z);
        }
    }
#else
    for (const auto& p : pts) {
        bmin[0] = std::min(bmin[0], p.x); bmax[0] = std::max(bmax[0], p.x);
        bmin[1] = std::min(bmin[1], p.y); bmax[1] = std::max(bmax[1], p.y);
        bmin[2] = std::min(bmin[2], p.z); bmax[2] = std::max(bmax[2], p.z);
    }
#endif
    for (int k = 0; k < 3; ++k) { bmin[k] -= 0.001f; bmax[k] += 0.001f; }

    hdr_.magic       = OOC_MAGIC;
    hdr_.version     = OOC_VERSION;
    hdr_.totalPoints = pts.size();
    std::memcpy(hdr_.globalBmin, bmin, 12);
    std::memcpy(hdr_.globalBmax, bmax, 12);

    qInfo() << "Building octree for" << pts.size() << "points...";

    // ── Pre-allocate output file with placeholder header + node block ────────
    // Reserve space for an upper-bound number of nodes so we can seek back
    // and write real NodeDescs after recursion fills them in.
    const uint64_t totalPts = pts.size();
    // treeNodeBound() is now a distribution-independent upper bound (≥ the real
    // node count for ANY input), so a single value drives the file pre-allocation,
    // the nodes_ reservation (no mid-build reallocation under OpenMP), and the
    // end-of-build safety check.
    uint64_t maxNodes = std::max(treeNodeBound(static_cast<int64_t>(totalPts), 0),
                                 uint64_t{1024});

    uint64_t dataBase = sizeof(OocHeader) + maxNodes * sizeof(NodeDesc);
    dataBase = (dataBase + 63) & ~uint64_t{63};

    std::ofstream f(outPath.toStdString(), std::ios::binary | std::ios::trunc);
    if (!f) { qWarning() << "Cannot write" << outPath; return false; }

    // Write zeroed placeholder header + node block
    {
        OocHeader zeroHdr{};
        f.write(reinterpret_cast<const char*>(&zeroHdr), sizeof(zeroHdr));
        NodeDesc zeroNode{};
        for (uint64_t i = 0; i < maxNodes; ++i)
            f.write(reinterpret_cast<const char*>(&zeroNode), sizeof(zeroNode));
        // Alignment padding
        uint64_t pos = sizeof(OocHeader) + maxNodes * sizeof(NodeDesc);
        while (pos < dataBase) { f.put('\0'); ++pos; }
    }

    // ── Build octree, writing node data directly to f ────────────────────────
    nodes_.clear();
    nodes_.reserve(static_cast<size_t>(maxNodes));
    outFile_          = &f;
    buildWriteOffset_ = dataBase;

    allocNode(nodes_);
    bool ok = buildNode(pts, bmin, bmax, 0, 0);

    outFile_          = nullptr;

    if (!ok) { qWarning() << "buildNode failed (I/O error?)"; return false; }

    const uint64_t realNodeCount = nodes_.size();
    if (realNodeCount > maxNodes) {
        qWarning() << "Node count exceeded estimate:" << realNodeCount << ">" << maxNodes;
        return false;
    }

    qInfo() << "  Nodes:" << realNodeCount
            << "  Written:" << buildWriteOffset_ / (1024*1024) << "MB";

    // ── Seek back and write real header + node array ─────────────────────────
    hdr_.nodeCount = static_cast<uint32_t>(realNodeCount);
    f.seekp(0);
    f.write(reinterpret_cast<const char*>(&hdr_), sizeof(hdr_));
    for (const auto& nd : nodes_)
        f.write(reinterpret_cast<const char*>(&nd), sizeof(nd));

    if (!f.good()) { qWarning() << "Write error finalising" << outPath; return false; }

    path_ = outPath;
    return true;
}

// ── OocCloud::buildStreaming ─────────────────────────────────────────────────
//
//   For files whose point data does not fit in RAM.
//
//   Algorithm (single file read):
//   1. Stream all points through readerFn, binning them into 8 temporary
//      sector files (one per top-level octant of the world-space bbox).
//      Each bin is buffered to keep I/O large.
//   2. Load each sector file sequentially into RAM, build its sub-octree via
//      the existing buildNode(), and collect a subsample for the root node.
//   3. Write the root node sample, then seek back to finalise the header.
//
//   Peak RAM ≈ largest_sector_size × 16 bytes.
//   For a 30 GB cloud on 8 GB RAM: each of the 8 sectors is ~3.75 GB.
//   If that is still too large, increase SPLIT_DEPTH to 2 (64 sectors, ~470 MB
//   each for 30 GB), which needs at most ~470 MB of working RAM per sector.

bool OocCloud::buildStreaming(const QString& outPath,
                              const float rawBmin[3], const float rawBmax[3],
                              std::function<bool(BatchCb, QString*)> readerFn,
                              QString* error)
{
    // ── Bbox with safety margin ──────────────────────────────────────────────
    float bmin[3] = { rawBmin[0]-0.001f, rawBmin[1]-0.001f, rawBmin[2]-0.001f };
    float bmax[3] = { rawBmax[0]+0.001f, rawBmax[1]+0.001f, rawBmax[2]+0.001f };
    const float cx0 = (bmin[0]+bmax[0])*0.5f;
    const float cy0 = (bmin[1]+bmax[1])*0.5f;
    const float cz0 = (bmin[2]+bmax[2])*0.5f;

    // 2-level split → 64 sectors.
    // For a 1.28 B-point cloud: each sector ≈ 20 M pts = 320 MB.
    // Peak RAM per sector ≈ 2× sector size (remaining + sorted in buildNode) ≈ 640 MB.
    // This is ~8× less than the original 8-sector approach (2.56 GB per sector).
    constexpr int SPLIT_DEPTH = 2;    // buildNode starts at this tree level
    constexpr int SECT_COUNT  = 64;   // 8^2
    constexpr int WRITE_BUF   = 8192; // points per per-sector write buffer

    // ── Precompute level-1 sub-centers for each of the 8 level-0 octants ────
    // Used to bin each point to the correct level-1 sub-octant (oct1) given
    // that it already belongs to a level-0 octant (oct0).
    float cx1[8], cy1[8], cz1[8];
    for (int oct0 = 0; oct0 < 8; ++oct0) {
        float xlo = (oct0&1) ? cx0 : bmin[0],  xhi = (oct0&1) ? bmax[0] : cx0;
        float ylo = (oct0&2) ? cy0 : bmin[1],  yhi = (oct0&2) ? bmax[1] : cy0;
        float zlo = (oct0&4) ? cz0 : bmin[2],  zhi = (oct0&4) ? bmax[2] : cz0;
        cx1[oct0] = (xlo+xhi)*0.5f;
        cy1[oct0] = (ylo+yhi)*0.5f;
        cz1[oct0] = (zlo+zhi)*0.5f;
    }

    // ── Temp directory on the same filesystem as outPath ────────────────────
    QString tmpTemplate = QFileInfo(outPath).absolutePath() + "/.ooc_tmp_XXXXXX";
    QTemporaryDir tmpDir(tmpTemplate);
    if (!tmpDir.isValid()) {
        if (error) *error = "Cannot create temp directory next to " + outPath;
        return false;
    }

    // ── Open 64 sector temp files ────────────────────────────────────────────
    std::vector<std::ofstream> sectFiles(SECT_COUNT);
    for (int i = 0; i < SECT_COUNT; ++i) {
        sectFiles[i].open(
            (tmpDir.path() + QString("/%1.bin").arg(i)).toStdString(),
            std::ios::binary | std::ios::trunc);
        if (!sectFiles[i]) {
            if (error) *error = "Cannot create sector temp file";
            return false;
        }
    }

    std::vector<std::vector<Point3f>> sectBufs(SECT_COUNT);
    for (auto& b : sectBufs) b.reserve(WRITE_BUF);

    auto flushSector = [&](int s) {
        auto& b = sectBufs[s];
        if (!b.empty()) {
            sectFiles[s].write(
                reinterpret_cast<const char*>(b.data()),
                static_cast<std::streamsize>(b.size() * sizeof(Point3f)));
            b.clear();
        }
    };

    // ── Pass 1: stream file, bin each point to one of 64 sector files ────────
    // sectCounts[i] tracks points landed in sector i; used after pass 1 to
    // derive a tight per-sector node-count bound without re-reading files.
    int64_t totalN = 0;
    std::vector<int64_t> sectCounts(SECT_COUNT, 0);
    bool readOk = readerFn(
        [&](std::vector<Point3f>&& batch, int64_t /*total*/) {
#if defined(_OPENMP)
            if (batch.empty()) return;

            const bool useParallelBatch = (!omp_in_parallel() && batch.size() >= 200000);
            if (!useParallelBatch) {
                for (auto& p : batch) {
                    int oct0 = ((p.x >= cx0)?1:0) | ((p.y >= cy0)?2:0) | ((p.z >= cz0)?4:0);
                    int oct1 = ((p.x >= cx1[oct0])?1:0)
                             | ((p.y >= cy1[oct0])?2:0)
                             | ((p.z >= cz1[oct0])?4:0);
                    int sect = oct0 * 8 + oct1;
                    sectBufs[sect].push_back(p);
                    if (static_cast<int>(sectBufs[sect].size()) >= WRITE_BUF)
                        flushSector(sect);
                    ++sectCounts[sect];
                    ++totalN;
                }
                return;
            }

            const int64_t n = static_cast<int64_t>(batch.size());
            const int threadCount = std::max(1, omp_get_max_threads());
            std::vector<std::array<std::vector<Point3f>, SECT_COUNT>> tlsBufs(
                static_cast<size_t>(threadCount));
            std::vector<std::array<int64_t, SECT_COUNT>> tlsCounts(
                static_cast<size_t>(threadCount), std::array<int64_t, SECT_COUNT>{});

#pragma omp parallel num_threads(threadCount)
            {
                const int tid = omp_get_thread_num();
                const int64_t start = (n * tid) / threadCount;
                const int64_t end   = (n * (tid + 1)) / threadCount;

                auto& localBufs = tlsBufs[static_cast<size_t>(tid)];
                auto& localCnts = tlsCounts[static_cast<size_t>(tid)];
                localCnts.fill(0);

                for (int64_t idx = start; idx < end; ++idx) {
                    const auto& p = batch[static_cast<size_t>(idx)];
                    int oct0 = ((p.x >= cx0)?1:0) | ((p.y >= cy0)?2:0) | ((p.z >= cz0)?4:0);
                    int oct1 = ((p.x >= cx1[oct0])?1:0)
                             | ((p.y >= cy1[oct0])?2:0)
                             | ((p.z >= cz1[oct0])?4:0);
                    int sect = oct0 * 8 + oct1;
                    localBufs[sect].push_back(p);
                    ++localCnts[sect];
                }
            }

            for (int t = 0; t < threadCount; ++t) {
                for (int sect = 0; sect < SECT_COUNT; ++sect) {
                    auto& src = tlsBufs[static_cast<size_t>(t)][sect];
                    if (!src.empty()) {
                        auto& dst = sectBufs[sect];
                        dst.insert(dst.end(),
                                   std::make_move_iterator(src.begin()),
                                   std::make_move_iterator(src.end()));
                        if (static_cast<int>(dst.size()) >= WRITE_BUF)
                            flushSector(sect);
                    }
                    const int64_t c = tlsCounts[static_cast<size_t>(t)][sect];
                    sectCounts[sect] += c;
                    totalN += c;
                }
            }
#else
            for (auto& p : batch) {
                int oct0 = ((p.x >= cx0)?1:0) | ((p.y >= cy0)?2:0) | ((p.z >= cz0)?4:0);
                int oct1 = ((p.x >= cx1[oct0])?1:0)
                         | ((p.y >= cy1[oct0])?2:0)
                         | ((p.z >= cz1[oct0])?4:0);
                int sect = oct0 * 8 + oct1;
                sectBufs[sect].push_back(p);
                if (static_cast<int>(sectBufs[sect].size()) >= WRITE_BUF)
                    flushSector(sect);
                ++sectCounts[sect];
                ++totalN;
            }
#endif
        },
        error);

    if (!readOk) return false;

    for (int i = 0; i < SECT_COUNT; ++i) { flushSector(i); sectFiles[i].close(); }
    sectBufs.clear();
    sectBufs.shrink_to_fit();

    qInfo() << "buildStreaming: binned" << totalN << "pts into" << SECT_COUNT << "sectors";

    // ── Setup output file (placeholder header + node block) ──────────────────
    hdr_.magic       = OOC_MAGIC;
    hdr_.version     = OOC_VERSION;
    hdr_.totalPoints = static_cast<uint64_t>(totalN);
    std::memcpy(hdr_.globalBmin, bmin, 12);
    std::memcpy(hdr_.globalBmax, bmax, 12);

    // Compute maxNodes from actual per-sector point counts using treeNodeBound(),
    // which is a distribution-independent upper bound (≥ real node count for ANY
    // input). One value drives the file pre-allocation, the nodes_ reservation
    // (no mid-build reallocation under OpenMP), and the end-of-build safety check.
    // skeleton nodes = root(1) + 8 oct0 nodes + up to SECT_COUNT sector roots.
    uint64_t maxNodes = 1 + 8 + static_cast<uint64_t>(SECT_COUNT);
    for (int i = 0; i < SECT_COUNT; ++i)
        maxNodes += treeNodeBound(sectCounts[i], SPLIT_DEPTH);
    maxNodes = std::max(maxNodes, uint64_t{4096});
    uint64_t dataBase = sizeof(OocHeader) + maxNodes * sizeof(NodeDesc);
    dataBase = (dataBase + 63) & ~uint64_t{63};

    std::ofstream outF(outPath.toStdString(), std::ios::binary | std::ios::trunc);
    if (!outF) {
        if (error) *error = "Cannot create: " + outPath;
        return false;
    }
    {
        OocHeader zh{}; outF.write(reinterpret_cast<const char*>(&zh), sizeof(zh));
        NodeDesc  zn{};
        for (uint64_t i = 0; i < maxNodes; ++i)
            outF.write(reinterpret_cast<const char*>(&zn), sizeof(zn));
        uint64_t pos = sizeof(OocHeader) + maxNodes * sizeof(NodeDesc);
        while (pos < dataBase) { outF.put('\0'); ++pos; }
    }

    nodes_.clear();
    nodes_.reserve(static_cast<size_t>(maxNodes));
    outFile_          = &outF;
    buildWriteOffset_ = dataBase;

    // ── Allocate root (level 0) and 8 level-1 intermediate nodes ─────────────
    // All octree indices are stable because nodes_ is pre-reserved to maxNodes
    // (no reallocation can occur, so index-based access is safe throughout).
    int rootIdx = allocNode(nodes_);
    std::memcpy(nodes_[rootIdx].bmin, bmin, 12);
    std::memcpy(nodes_[rootIdx].bmax, bmax, 12);
    nodes_[rootIdx].level = 0;

    int oct0NodeIdx[8];
    for (int oct0 = 0; oct0 < 8; ++oct0) {
        float b1min[3], b1max[3];
        b1min[0]=(oct0&1)?cx0:bmin[0]; b1max[0]=(oct0&1)?bmax[0]:cx0;
        b1min[1]=(oct0&2)?cy0:bmin[1]; b1max[1]=(oct0&2)?bmax[1]:cy0;
        b1min[2]=(oct0&4)?cz0:bmin[2]; b1max[2]=(oct0&4)?bmax[2]:cz0;
        oct0NodeIdx[oct0] = allocNode(nodes_);
        std::memcpy(nodes_[oct0NodeIdx[oct0]].bmin, b1min, 12);
        std::memcpy(nodes_[oct0NodeIdx[oct0]].bmax, b1max, 12);
        nodes_[oct0NodeIdx[oct0]].level = 1;
    }

    // ── Pass 2: build each sector's subtree, assemble the 2-level skeleton ───
    std::vector<Point3f> rootSample;
    rootSample.reserve(INTERNAL_MAX);

    for (int oct0 = 0; oct0 < 8; ++oct0) {
        float b1min[3], b1max[3];
        b1min[0]=(oct0&1)?cx0:bmin[0]; b1max[0]=(oct0&1)?bmax[0]:cx0;
        b1min[1]=(oct0&2)?cy0:bmin[1]; b1max[1]=(oct0&2)?bmax[1]:cy0;
        b1min[2]=(oct0&4)?cz0:bmin[2]; b1max[2]=(oct0&4)?bmax[2]:cz0;

        std::vector<Point3f> oct0Sample;
        oct0Sample.reserve(INTERNAL_MAX);

        for (int oct1 = 0; oct1 < 8; ++oct1) {
            const int sect = oct0 * 8 + oct1;

            float b2min[3], b2max[3];
            b2min[0]=(oct1&1)?cx1[oct0]:b1min[0]; b2max[0]=(oct1&1)?b1max[0]:cx1[oct0];
            b2min[1]=(oct1&2)?cy1[oct0]:b1min[1]; b2max[1]=(oct1&2)?b1max[1]:cy1[oct0];
            b2min[2]=(oct1&4)?cz1[oct0]:b1min[2]; b2max[2]=(oct1&4)?b1max[2]:cz1[oct0];

            // Load sector file into RAM (peak ≈ sector_size × 2 in buildNode)
            std::vector<Point3f> sectPts;
            {
                std::ifstream sf(
                    (tmpDir.path() + QString("/%1.bin").arg(sect)).toStdString(),
                    std::ios::binary);
                if (!sf) continue;
                sf.seekg(0, std::ios::end);
                const auto fileBytes = static_cast<size_t>(sf.tellg());
                if (fileBytes == 0) continue;
                sf.seekg(0);
                sectPts.resize(fileBytes / sizeof(Point3f));
                sf.read(reinterpret_cast<char*>(sectPts.data()),
                        static_cast<std::streamsize>(fileBytes));
            }
            if (sectPts.empty()) continue;

            qInfo() << "  sector" << sect << ":" << sectPts.size() << "pts";

            // Collect proportional subsample for the oct0 intermediate node
            {
                int64_t stride = std::max<int64_t>(1,
                    static_cast<int64_t>(sectPts.size()) * 8 / INTERNAL_MAX);
                for (int64_t i = 0; i < static_cast<int64_t>(sectPts.size())
                                && static_cast<int>(oct0Sample.size()) < INTERNAL_MAX;
                     i += stride)
                    oct0Sample.push_back(sectPts[static_cast<size_t>(i)]);
            }

            // Build sector subtree starting at depth SPLIT_DEPTH
            int sectNodeIdx = allocNode(nodes_);
            nodes_[oct0NodeIdx[oct0]].childIdx[oct1] = sectNodeIdx;
            nodes_[oct0NodeIdx[oct0]].childMask |= static_cast<uint8_t>(1 << oct1);

            if (!buildNode(sectPts, b2min, b2max, SPLIT_DEPTH, sectNodeIdx)) {
                outFile_ = nullptr;
                if (error) *error = QString("buildNode failed for sector %1").arg(sect);
                return false;
            }
            // sectPts is now empty (capacity freed inside buildNode); its stack
            // frame is also destroyed here at the end of the oct1 loop body.
        }

        if (nodes_[oct0NodeIdx[oct0]].childMask == 0) continue; // empty octant

        // Write oct0 intermediate node sample
        nodes_[oct0NodeIdx[oct0]].pointCount = static_cast<uint32_t>(oct0Sample.size());
        nodes_[oct0NodeIdx[oct0]].dataOffset = buildWriteOffset_;
        if (!oct0Sample.empty()) {
            outF.write(reinterpret_cast<const char*>(oct0Sample.data()),
                       static_cast<std::streamsize>(oct0Sample.size() * sizeof(Point3f)));
            buildWriteOffset_ += static_cast<uint64_t>(oct0Sample.size() * sizeof(Point3f));
        }

        // Register oct0 node as child of root
        nodes_[rootIdx].childIdx[oct0] = oct0NodeIdx[oct0];
        nodes_[rootIdx].childMask     |= static_cast<uint8_t>(1 << oct0);

        // Collect subsample from oct0 for root node
        {
            int stride = std::max(1, static_cast<int>(oct0Sample.size()) * 8 / INTERNAL_MAX);
            for (int i = 0; i < static_cast<int>(oct0Sample.size())
                            && static_cast<int>(rootSample.size()) < INTERNAL_MAX;
                 i += stride)
                rootSample.push_back(oct0Sample[i]);
        }
    }

    // ── Write root node sample ────────────────────────────────────────────────
    nodes_[rootIdx].pointCount = static_cast<uint32_t>(rootSample.size());
    nodes_[rootIdx].dataOffset = buildWriteOffset_;
    outF.write(reinterpret_cast<const char*>(rootSample.data()),
               static_cast<std::streamsize>(rootSample.size() * sizeof(Point3f)));
    buildWriteOffset_ += static_cast<uint64_t>(rootSample.size() * sizeof(Point3f));
    outFile_ = nullptr;

    // ── Finalise: seek back and write real header + node array ───────────────
    hdr_.nodeCount = static_cast<uint32_t>(nodes_.size());
    if (nodes_.size() > maxNodes) {
        if (error) *error = "Node count exceeded estimate during streaming build";
        return false;
    }

    outF.seekp(0);
    outF.write(reinterpret_cast<const char*>(&hdr_), sizeof(hdr_));
    for (const auto& nd : nodes_)
        outF.write(reinterpret_cast<const char*>(&nd), sizeof(nd));

    if (!outF.good()) {
        if (error) *error = "I/O error finalising " + outPath;
        return false;
    }

    path_ = outPath;
    qInfo() << "buildStreaming done: nodes=" << nodes_.size()
            << "written=" << buildWriteOffset_ / (1024*1024) << "MB";
    return true;
}

// ── OocCloud::load ───────────────────────────────────────────────────────────

bool OocCloud::load(const QString& path)
{
    // ── Release any previous mapping ─────────────────────────────────────────
    if (mappedFile_) {
        munmap(mappedFile_, mappedSize_);
        mappedFile_ = nullptr;
        mappedSize_ = 0;
    }

    // ── Read header and node descriptors ─────────────────────────────────────
    std::ifstream f(path.toStdString(), std::ios::binary);
    if (!f) { qWarning() << "Cannot open" << path; return false; }

    f.read(reinterpret_cast<char*>(&hdr_), sizeof(hdr_));
    if (hdr_.magic != OOC_MAGIC) {
        qWarning() << "Bad magic in" << path;
        return false;
    }

    nodes_.resize(hdr_.nodeCount);
    f.read(reinterpret_cast<char*>(nodes_.data()),
           static_cast<std::streamsize>(hdr_.nodeCount * sizeof(NodeDesc)));
    f.close();

    // ── Build parent-index map (O(N), ~150 KB for 38 k nodes) ───────────────
    parentOf_.assign(hdr_.nodeCount, -1);
    for (int i = 0; i < static_cast<int>(hdr_.nodeCount); ++i)
        for (int c = 0; c < 8; ++c)
            if (nodes_[i].childIdx[c] >= 0)
                parentOf_[nodes_[i].childIdx[c]] = i;

    path_ = path;

    // ── Memory-map the entire file ────────────────────────────────────────────
    // After this, loadNodeData() becomes a plain memcpy — no per-call syscalls.
    int fd = ::open(path.toStdString().c_str(), O_RDONLY);
    if (fd >= 0) {
        struct stat sb;
        if (fstat(fd, &sb) == 0 && sb.st_size > 0) {
            mappedSize_ = static_cast<size_t>(sb.st_size);
            void* m = mmap(nullptr, mappedSize_, PROT_READ, MAP_SHARED, fd, 0);
            if (m != MAP_FAILED) {
                mappedFile_ = m;
                // Hint: node data is accessed in random order (LOD traversal)
                madvise(mappedFile_, mappedSize_, MADV_RANDOM);
            } else {
                qWarning() << "mmap failed, falling back to per-call file I/O";
                mappedSize_ = 0;
            }
        }
        ::close(fd);
    }

    qInfo() << "Loaded cloud:" << hdr_.totalPoints << "pts,"
            << hdr_.nodeCount << "nodes, mmap="
            << (mappedFile_ ? "yes" : "no") << "from" << path;
    return true;
}

// ── OocCloud::loadNodeData ───────────────────────────────────────────────────
// Thread-safe.
// Fast path (mmap available): plain memcpy, zero syscalls.
// Fallback: opens its own file descriptor per call.

bool OocCloud::loadNodeData(int nodeIdx, std::vector<Point3f>& out) const
{
    const NodeDesc& nd = nodes_[nodeIdx];
    out.resize(nd.pointCount);
    if (nd.pointCount == 0) return true;

    const size_t bytes = nd.pointCount * sizeof(Point3f);

    if (mappedFile_) {
        std::memcpy(out.data(),
                    static_cast<const char*>(mappedFile_) + nd.dataOffset,
                    bytes);
        return true;
    }

    // Fallback: per-call file I/O
    std::ifstream f(path_.toStdString(), std::ios::binary);
    if (!f) return false;
    f.seekg(static_cast<std::streamoff>(nd.dataOffset));
    f.read(reinterpret_cast<char*>(out.data()),
           static_cast<std::streamsize>(bytes));
    return f.good();
}

// ── OocCloud::nodeDataView ───────────────────────────────────────────────────
// Returns a direct pointer into the mmap'd file — zero-copy access.
// The caller must not write through this pointer or retain it past the next load().

const Point3f* OocCloud::nodeDataView(int nodeIdx) const
{
    if (!mappedFile_) return nullptr;
    return reinterpret_cast<const Point3f*>(
        static_cast<const char*>(mappedFile_) + nodes_[nodeIdx].dataOffset);
}
