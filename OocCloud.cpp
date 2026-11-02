#include "OocCloud.h"
#include "CloudReader.h"      // availableSystemMemoryBytes() — sizes the pass-2 waves
#include "FileMapping.h"      // FileMapping::willNeed() — node read-ahead
#include <QDebug>
#include <QTemporaryDir>
#include <QFileInfo>
#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <numeric>
#include <random>
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#else
#include <sys/mman.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#endif

#if defined(_OPENMP)
#include <omp.h>
#endif
#if defined(__APPLE__)
#include <sys/sysctl.h>
#include <cstdlib>
#endif

// ── builderThreadCount ───────────────────────────────────────────────────────
//   Numero di thread da usare per la build.
//
//   Su Apple Silicon omp_get_max_threads() riporta P-core + E-core, ma questo
//   lavoro è limitato dalla banda di memoria, non dall'aritmetica: gli E-core
//   aggiungono poca portata e ogni barriera OpenMP finisce per aspettarli. Il
//   tempo misurato è sistematicamente peggiore col conteggio pieno che con i
//   soli core performance (M1, 40 M punti, build in memoria: 1.09 s con 8
//   thread contro 0.86 s con 4). Si preferiscono quindi i P-core — a meno che
//   l'utente non abbia fissato OMP_NUM_THREADS, che resta sempre l'ultima
//   parola.
static int builderThreadCount()
{
#if defined(_OPENMP)
    const int ompMax = std::max(1, omp_get_max_threads());
#if defined(__APPLE__)
    if (std::getenv("OMP_NUM_THREADS") == nullptr) {
        int    pcores = 0;
        size_t sz     = sizeof(pcores);
        if (sysctlbyname("hw.perflevel0.logicalcpu", &pcores, &sz, nullptr, 0) == 0
            && pcores > 0)
            return std::min(ompMax, pcores);
    }
#endif
    return ompMax;
#else
    return 1;
#endif
}

// ── Destructor ───────────────────────────────────────────────────────────────

OocCloud::~OocCloud()
{
    unmapFile();
}

// ── Platform-specific memory-mapping helpers ─────────────────────────────────
// Wraps mmap (POSIX) / MapViewOfFile (Windows) behind a single mappedFile_
// pointer so the rest of the class (memcpy fast path, nodeDataView) stays
// platform-agnostic.

void OocCloud::unmapFile()
{
#ifdef _WIN32
    if (mappedFile_) {
        UnmapViewOfFile(mappedFile_);
        mappedFile_ = nullptr;
    }
    if (mapObject_) {
        CloseHandle(static_cast<HANDLE>(mapObject_));
        mapObject_ = nullptr;
    }
#else
    if (mappedFile_) {
        munmap(mappedFile_, mappedSize_);
        mappedFile_ = nullptr;
    }
#endif
    mappedSize_ = 0;
}

bool OocCloud::mapFile(const QString& path)
{
#ifdef _WIN32
    std::wstring wpath = path.toStdWString();
    HANDLE hFile = CreateFileW(wpath.c_str(), GENERIC_READ, FILE_SHARE_READ,
                                nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (hFile == INVALID_HANDLE_VALUE) return false;

    LARGE_INTEGER size;
    if (!GetFileSizeEx(hFile, &size) || size.QuadPart <= 0) {
        CloseHandle(hFile);
        return false;
    }

    HANDLE hMap = CreateFileMappingW(hFile, nullptr, PAGE_READONLY, 0, 0, nullptr);
    CloseHandle(hFile); // the mapping object keeps its own reference to the file
    if (!hMap) return false;

    void* m = MapViewOfFile(hMap, FILE_MAP_READ, 0, 0, 0);
    if (!m) {
        CloseHandle(hMap);
        return false;
    }

    mappedFile_ = m;
    mappedSize_ = static_cast<size_t>(size.QuadPart);
    mapObject_  = hMap;
    return true;
#else
    int fd = ::open(path.toStdString().c_str(), O_RDONLY);
    if (fd < 0) return false;

    struct stat sb;
    if (fstat(fd, &sb) != 0 || sb.st_size <= 0) {
        ::close(fd);
        return false;
    }

    size_t size = static_cast<size_t>(sb.st_size);
    void* m = mmap(nullptr, size, PROT_READ, MAP_SHARED, fd, 0);
    ::close(fd);
    if (m == MAP_FAILED) return false;

    mappedFile_ = m;
    mappedSize_ = size;
    // MADV_SEQUENTIAL, despite the LOD traversal jumping between nodes that
    // are scattered through the file. The intuition that scattered visits
    // want MADV_RANDOM is wrong here, and measurably so: a node's payload is
    // one contiguous block of tens to hundreds of KB, so what MADV_RANDOM
    // actually suppresses is the clustering of the faults *within* each node,
    // turning one large read into dozens of synchronous page faults. On a
    // cold 2e7-point traversal that cost 1.67x on a 486M-point cloud and
    // 1.71x on a 1.28G-point one; warm re-reads and revisits after navigating
    // away were unaffected in both policies. Measured on macOS/APFS — the
    // pager's clustering policy is the OS's, so this is worth re-checking
    // rather than assuming on another platform.
    madvise(mappedFile_, mappedSize_, MADV_SEQUENTIAL);
    return true;
#endif
}

// ── adviseSequentialScan ─────────────────────────────────────────────────────
//   Switches the mapping between the MADV_SEQUENTIAL default set in mapFile()
//   and the MADV_RANDOM it used to carry. Exists so the benchmark can measure
//   the two against each other; nothing in the viewer calls it.
void OocCloud::adviseSequentialScan(bool on) const
{
    if (!mappedFile_ || mappedSize_ == 0) return;
#if defined(_WIN32)
    (void)on;   // no madvise equivalent; the mapping was opened without
                // FILE_FLAG_SEQUENTIAL_SCAN and re-opening it here is not
                // worth the complexity until measured on Windows.
#else
    madvise(mappedFile_, mappedSize_, on ? MADV_SEQUENTIAL : MADV_RANDOM);
#endif
}

// ── prefetchNode ─────────────────────────────────────────────────────────────
//   Point payload only: that is what a node load touches (warmPages). The
//   attribute block is read on demand by the attribute colour modes.
void OocCloud::prefetchNode(int nodeIdx) const
{
    const NodeDesc& nd = nodes_[static_cast<size_t>(nodeIdx)];
    FileMapping::willNeed(mappedFile_, mappedSize_, nd.dataOffset,
                          static_cast<uint64_t>(nd.pointCount) * sizeof(Point3f));
}

// ── Helpers ──────────────────────────────────────────────────────────────────

// Distribution-INDEPENDENT upper bound on the number of octree nodes produced
// by buildNode() for `nPts` points starting at tree level `startLevel`.
//
// Two valid upper bounds are combined (their minimum is still an upper bound):
//
//  1. Consumption bound.  Every internal node permanently consumes exactly
//     internalMax distinct points as its subsample (internal nodes have
//     count > leafMax > internalMax, so the subsample always fills).  A point
//     belongs to exactly one node, hence  #internal ≤ nPts / internalMax.
//     Every node has ≤ 8 children, so  #total ≤ 8·#internal + 1.
//     ⇒  total ≤ 8·(nPts / internalMax) + 1.   Holds for ANY distribution.
//
//     This is why validateBuildParams() enforces internalMax < leafMax: the
//     premise in brackets is what makes the bound an upper bound at all. With
//     the relation reversed an internal node can consume fewer than
//     internalMax points, #internal is no longer capped by nPts/internalMax,
//     and the pre-allocated node table can overflow.
//
//  2. Structural bound.  A full octree from startLevel..maxLevel:  Σ 8^k.
//     Tighter than (1) only for small nPts.
//
// NOTE: an earlier version summed 8^k until nPts/8^k ≤ leafMax. That is only
// correct for a *uniform* distribution — clustered data drives some nodes
// deeper than the uniform estimate and can exceed it, which corrupted the
// pre-allocated node block ("Node count exceeded estimate"). The consumption
// bound above is immune to clustering.
//
// Takes the parameters explicitly rather than reading the member: it is called
// before params_ would otherwise be meaningful, and passing them keeps the
// bound obviously tied to the values the build will actually use.
static uint64_t treeNodeBound(int64_t nPts, int startLevel,
                              const OocBuildParams& p)
{
    if (nPts <= 0) return 0;

    // (2) structural cap — perfect octree startLevel..maxLevel
    uint64_t geo = 0, levelNodes = 1;
    for (int lv = startLevel; lv <= static_cast<int>(p.maxLevel); ++lv) {
        geo += levelNodes;
        if (levelNodes > UINT64_MAX / 8) { geo = UINT64_MAX; break; }
        levelNodes *= 8;
    }

    // (1) consumption cap — 8·⌈nPts/internalMax⌉ + 1, with a small safety margin
    const uint64_t internalMax = std::max<uint64_t>(1, p.internalMax);
    uint64_t cons = 8ull * (static_cast<uint64_t>(nPts) / internalMax + 1) + 8;

    return std::min(geo, cons);
}

// ── validateBuildParams ──────────────────────────────────────────────────────
//
//   Every message names the consequence, because the caller is a user who has
//   to pick a different number and needs to know which direction helps. See
//   the derivations in OocBuildParams (OocCloud.h) for where the limits come
//   from.

bool OocCloud::validateBuildParams(const OocBuildParams& p, QString* why)
{
    auto fail = [&](const QString& msg) { if (why) *why = msg; return false; };

    if (p.internalMax < 1)
        return fail("Internal-node sample must be at least 1 point.");
    if (p.leafMax < 1)
        return fail("Leaf capacity must be at least 1 point.");
    if (p.maxLevel < 1)
        return fail("Depth cap must be at least 1.");

    // HARD: this is the premise of treeNodeBound()'s consumption bound. Break
    // it and the pre-allocated node table can overflow mid-build.
    if (p.internalMax >= p.leafMax)
        return fail(QString(
            "Internal-node sample (%1) must be smaller than leaf capacity (%2).\n\n"
            "The builder pre-allocates its node table from a bound that assumes "
            "every internal node holds fewer points than a leaf. With this "
            "relation reversed the bound no longer holds and the build fails "
            "part-way with \"node count exceeded estimate\".")
            .arg(p.internalMax).arg(p.leafMax));

    // The root is always part of the LOD cut, and every node of the cut is read
    // WHOLE even when only a fraction of it is drawn (LodManager::assignTakes
    // thins at upload time, not at load time). A root larger than the smallest
    // interactive budget therefore means paying for more points than the drag
    // frame can ever show, on every single frame.
    if (p.internalMax > kInteractBudgetFloorPoints)
        return fail(QString(
            "Internal-node sample (%1) exceeds the smallest interactive draw "
            "budget (%2 points).\n\n"
            "The root node is always drawn, so every frame would read more "
            "points than it can display and dragging would stutter on a "
            "low-memory machine.")
            .arg(p.internalMax).arg(kInteractBudgetFloorPoints));

    // SOFT-ish, but a real precision wall: below the float32 resolution of the
    // coordinates the midpoint test cannot separate points any further.
    if (p.maxLevel > 24)
        return fail(QString(
            "Depth cap of %1 is past the float32 precision limit (24).\n\n"
            "Node boxes are float32 and halve each level; beyond ~24 levels the "
            "split plane no longer separates distinct points, so the extra "
            "levels only add empty nodes.").arg(p.maxLevel));

    return true;
}

// ── Build-time output helpers ────────────────────────────────────────────────
//
// openOutput pre-sizes the file to reserveBytes (header + node table + padding)
// in one call. The previous code wrote that region as an explicit loop of zeroed
// NodeDescs — for a billion-point cloud that is over a million 80-byte writes
// before the build even starts. ftruncate/SetEndOfFile produces the same zeroed
// bytes instantly.

bool OocCloud::openOutput(const QString& path, uint64_t reserveBytes, QString* error)
{
#ifdef _WIN32
    std::wstring wpath = path.toStdWString();
    HANDLE h = CreateFileW(wpath.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr,
                            CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (h == INVALID_HANDLE_VALUE) {
        if (error) *error = "Cannot create: " + path;
        return false;
    }
    LARGE_INTEGER li; li.QuadPart = static_cast<LONGLONG>(reserveBytes);
    if (!SetFilePointerEx(h, li, nullptr, FILE_BEGIN) || !SetEndOfFile(h)) {
        CloseHandle(h);
        if (error) *error = "Cannot pre-size: " + path;
        return false;
    }
    outHandle_ = h;
#else
    int fd = ::open(path.toStdString().c_str(), O_RDWR | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) {
        if (error) *error = "Cannot create: " + path;
        return false;
    }
    if (::ftruncate(fd, static_cast<off_t>(reserveBytes)) != 0) {
        ::close(fd);
        if (error) *error = "Cannot pre-size: " + path;
        return false;
    }
    outFd_ = fd;
#endif
    buildWriteOffset_.store(reserveBytes, std::memory_order_relaxed);
    return true;
}

void OocCloud::closeOutput()
{
#ifdef _WIN32
    if (outHandle_) { CloseHandle(static_cast<HANDLE>(outHandle_)); outHandle_ = nullptr; }
#else
    if (outFd_ >= 0) { ::close(outFd_); outFd_ = -1; }
#endif
}

// Positional write: no shared seek cursor, so concurrent callers targeting
// disjoint ranges need no synchronisation at all. Loops because both pwrite and
// WriteFile are allowed to transfer fewer bytes than requested.
bool OocCloud::writeAt(uint64_t offset, const void* data, size_t bytes) const
{
    if (bytes == 0) return true;
    const char* p = static_cast<const char*>(data);
#ifdef _WIN32
    while (bytes > 0) {
        OVERLAPPED ov{};
        ov.Offset     = static_cast<DWORD>(offset & 0xFFFFFFFFull);
        ov.OffsetHigh = static_cast<DWORD>(offset >> 32);
        const DWORD chunk = static_cast<DWORD>(std::min<size_t>(bytes, 1u << 30));
        DWORD written = 0;
        if (!WriteFile(static_cast<HANDLE>(outHandle_), p, chunk, &written, &ov) || written == 0)
            return false;
        p      += written;
        offset += written;
        bytes  -= written;
    }
#else
    while (bytes > 0) {
        const ssize_t n = ::pwrite(outFd_, p, bytes, static_cast<off_t>(offset));
        if (n < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        if (n == 0) return false;
        p      += n;
        offset += static_cast<uint64_t>(n);
        bytes  -= static_cast<size_t>(n);
    }
#endif
    return true;
}

// ── v3 output helpers ────────────────────────────────────────────────────────

void OocCloud::beginOutput(const OocSourceInfo& src, uint64_t totalPoints,
                            const float bmin[3], const float bmax[3])
{
    hdr_ = OocHeader{};
    hdr_.magic       = OOC_MAGIC;
    hdr_.version     = OOC_VERSION;
    hdr_.totalPoints = totalPoints;
    std::memcpy(hdr_.globalBmin, bmin, 12);
    std::memcpy(hdr_.globalBmax, bmax, 12);
    hdr_.internalMax = params_.internalMax;
    hdr_.leafMax     = params_.leafMax;
    hdr_.maxLevel    = params_.maxLevel;

    // The origin is recorded even for a geometry-only build. It costs 24 bytes
    // and it is the difference between a file that knows where it is and one
    // whose coordinates are metres from a point nobody wrote down.
    hdr_.originX = src.origin[0];
    hdr_.originY = src.origin[1];
    hdr_.originZ = src.origin[2];
    origin_[0] = src.origin[0];
    origin_[1] = src.origin[1];
    origin_[2] = src.origin[2];

    attrStride_             = src.attrRecordStride();
    hdr_.attrStride         = attrStride_;
    hdr_.attrSchema         = static_cast<uint32_t>(src.schema);
    hdr_.attrFlags          = src.storeSourceIndex ? OocAttr_SourceIndex : 0u;
    hdr_.canonFieldMask     = src.canonFieldMask;
    hdr_.sourceFormat       = static_cast<uint32_t>(src.format);
    hdr_.sourcePointRecLen  = src.lasRecordLen;
    hdr_.sourcePointFormat  = src.lasPointFormat;

    blobs_ = src.blobs;
    if (!src.crsWkt.isEmpty()) {
        // Promoted to its own blob even when the same WKT is already inside a
        // LAS VLR: a consumer should be able to read the CRS without knowing
        // how to parse the source format's metadata region.
        OocBlob wkt;
        wkt.tag  = OocBlobTag::Wkt;
        wkt.data = src.crsWkt.toUtf8();
        blobs_.push_back(std::move(wkt));
    }
}

uint64_t OocCloud::metadataBlockBytes(uint64_t maxNodes) const
{
    uint64_t bytes = sizeof(OocHeader) + maxNodes * sizeof(NodeDesc);
    if (attrStride_) bytes += maxNodes * sizeof(NodeAttrDesc);
    // 64-byte alignment keeps the point payload naturally aligned after the
    // tables and generally improves mmap/cache friendliness.
    return (bytes + 63) & ~uint64_t{63};
}

void OocCloud::reserveRegions(uint64_t dataBase, uint64_t totalPoints)
{
    // The attribute table sits immediately after the node table, inside the
    // block openOutput() has already zero-filled.
    hdr_.attrTableOffset = attrStride_
        ? sizeof(OocHeader) + static_cast<uint64_t>(nodes_.size()) * sizeof(NodeDesc)
        : 0;

    const uint64_t pointBytes = totalPoints * sizeof(Point3f);
    const uint64_t attrBytes  = totalPoints * attrStride_;

    // The octree is a partition — every point is written exactly once — so the
    // point region's final size is known before a single node is emitted, and
    // the attribute region can start where it ends without a second pass.
    buildWriteOffset_.store(dataBase, std::memory_order_relaxed);
    attrWriteOffset_.store(dataBase + pointBytes, std::memory_order_relaxed);
    attrRegionEnd_       = dataBase + pointBytes + attrBytes;
    hdr_.attrBytesTotal  = attrBytes;
}

// ── writeNodePayload ─────────────────────────────────────────────────────────
//   The one place a node's data reaches the .ooc file. Called for leaves (with
//   every point of the cell) and for internal nodes (with only the subsample),
//   so the on-disk format does not distinguish the two: dataOffset/pointCount
//   is all loadNodeData() needs for either.
//
//   Sibling subtrees run this concurrently on one output file, but only the
//   range *reservation* is contended: one fetch_add hands this node a private
//   slice of each region, and the writes then happen outside any lock via
//   pwrite. Holding a mutex across the write — as an ofstream would require —
//   would serialize every builder thread on disk I/O.

bool OocCloud::writeNodePayload(int selfIdx, PointSet& data)
{
    const uint64_t n       = static_cast<uint64_t>(data.size());
    const uint64_t ptBytes = n * sizeof(Point3f);
    const uint64_t ptOff   = buildWriteOffset_.fetch_add(ptBytes, std::memory_order_relaxed);

    nodes_[selfIdx].dataOffset = ptOff;
    nodes_[selfIdx].pointCount = static_cast<uint32_t>(n);

    bool ok = writeAt(ptOff, data.xyz.data(), static_cast<size_t>(ptBytes));

    if (ok && attrStride_) {
        const uint64_t aBytes = n * attrStride_;
        const uint64_t aOff   = attrWriteOffset_.fetch_add(aBytes, std::memory_order_relaxed);
        attrNodes_[selfIdx].attrOffset = aOff;
        attrNodes_[selfIdx].attrCount  = static_cast<uint32_t>(n);
        ok = writeAt(aOff, data.attr.data(), static_cast<size_t>(aBytes));
    }

    data.clear();   // libera subito la RAM del payload appena scritto su disco
    return ok;
}

// ── finalizeOutput ───────────────────────────────────────────────────────────
//   Common tail of both builders: the blob payload and its directory go at the
//   end of the file, then the header and the two index tables are written over
//   the region reserved for them at the start. Point and attribute payloads,
//   already on disk, are never moved — only the index changes.

bool OocCloud::finalizeOutput(const QString& outPath, QString* error)
{
    // ── Blob payload, then the directory describing it ───────────────────────
    uint64_t cursor = attrRegionEnd_;
    std::vector<OocBlobEntry> dir;
    dir.reserve(blobs_.size());

    for (const auto& b : blobs_) {
        OocBlobEntry e{};
        e.tag    = b.tag;
        e.flags  = b.flags;
        e.offset = cursor;
        e.size   = static_cast<uint64_t>(b.data.size());
        if (e.size && !writeAt(cursor, b.data.constData(), static_cast<size_t>(e.size))) {
            closeOutput();
            if (error) *error = "I/O error writing metadata blob to " + outPath;
            return false;
        }
        cursor += e.size;
        cursor  = (cursor + 7) & ~uint64_t{7};   // keep the directory 8-B aligned
        dir.push_back(e);
    }

    if (!dir.empty()) {
        hdr_.blobDirOffset = cursor;
        hdr_.blobCount     = static_cast<uint32_t>(dir.size());
        if (!writeAt(cursor, dir.data(), dir.size() * sizeof(OocBlobEntry))) {
            closeOutput();
            if (error) *error = "I/O error writing blob directory to " + outPath;
            return false;
        }
    }

    // ── Header + node table + attribute table ────────────────────────────────
    hdr_.nodeCount = static_cast<uint32_t>(nodes_.size());

    bool ok = writeAt(0, &hdr_, sizeof(hdr_))
           && writeAt(sizeof(hdr_), nodes_.data(), nodes_.size() * sizeof(NodeDesc));

    if (ok && hdr_.attrTableOffset)
        ok = writeAt(hdr_.attrTableOffset, attrNodes_.data(),
                     attrNodes_.size() * sizeof(NodeAttrDesc));

    closeOutput();

    if (!ok) {
        if (error) *error = "I/O error finalising " + outPath;
        return false;
    }
    path_ = outPath;
    return true;
}

// ── newNode ──────────────────────────────────────────────────────────────────
//   nodes_ is the in-memory, index-addressable node table mirroring what gets
//   serialized on disk; indices are stable handles used throughout recursion and
//   in parent/child references.
//
//   nodes_ is pre-sized (not merely reserved) to a distribution-independent
//   upper bound before any thread starts, so claiming a slot is a single atomic
//   increment — no mutex, and no push_back that could reallocate under a thread
//   holding a NodeDesc reference. Overrunning the bound cannot corrupt memory:
//   it latches buildFailed_ and returns -1, which callers propagate as an error.
int OocCloud::newNode(int level, const float bmin[3], const float bmax[3])
{
    const uint32_t idx = nodeCursor_.fetch_add(1, std::memory_order_relaxed);
    if (idx >= nodes_.size()) {
        buildFailed_.store(true, std::memory_order_relaxed);
        return -1;
    }
    NodeDesc& nd = nodes_[idx];
    nd = NodeDesc{};
    nd.selfIdx   = static_cast<int32_t>(idx);
    nd.level     = level;
    nd.childMask = 0;
    std::fill(std::begin(nd.childIdx), std::end(nd.childIdx), -1);
    std::memcpy(nd.bmin, bmin, 12);
    std::memcpy(nd.bmax, bmax, 12);
    return static_cast<int>(idx);
}

// ── Deterministic per-node sampling RNG ─────────────────────────────────────
//   Internal-node subsamples are drawn with a locally-owned RNG rather than a
//   shared/global one, so builder threads never contend on (or race through)
//   RNG state. The seed is derived from the node's own SPATIAL identity —
//   its bbox and tree level, each a fixed bisection of the parent computed
//   identically no matter which thread runs it — rather than from selfIdx
//   (the nodes_[] slot newNode() hands out). selfIdx comes from a shared
//   atomic counter (nodeCursor_) that concurrently-running sibling subtrees
//   race for, so the *same* spatial cell can land on a *different* slot
//   index from run to run depending on OpenMP scheduling; seeding off it
//   would make the sample itself scheduling-dependent, defeating the point.
//   bmin/bmax/level are bitwise identical every run, so the sample they seed
//   is too — never off wall-clock time, thread id, or memory address.
static inline uint64_t mixBits64(uint64_t x)
{
    x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ULL;
    x = (x ^ (x >> 27)) * 0x94D049BB133111EBULL;
    return x ^ (x >> 31);
}

static std::mt19937_64 nodeSampleRng(const float bmin[3], const float bmax[3], int level)
{
    uint32_t words[7];
    std::memcpy(words,     bmin, 12);
    std::memcpy(words + 3, bmax, 12);
    words[6] = static_cast<uint32_t>(level);

    uint64_t seed = 0x9E3779B97F4A7C15ULL;
    for (uint32_t w : words)
        seed = mixBits64(seed ^ w);
    return std::mt19937_64(seed);
}

// ── Selection sampling (Knuth's Algorithm S, TAOCP Vol.2 §3.4.2) ────────────
//   Visits a population of `left` not-yet-seen items left-to-right; for each
//   one, select() decides "keep it in the sample" with probability
//   need/left, then advances both counters. Over a full pass this yields
//   exactly `need` picks, drawn uniformly from all C(left,need) subsets, in a
//   single O(left) scan with O(1) extra memory — no auxiliary index array,
//   and indices come out in ascending order for free (useful where a caller
//   compacts survivors in place, see buildNode below). uniform_int_distribution
//   is used instead of rng() % left to avoid modulo bias.
struct SelectionSampler {
    int64_t need;
    int64_t left;
    std::mt19937_64& rng;

    bool select()
    {
        bool take = false;
        if (need > 0) {
            std::uniform_int_distribution<int64_t> d(0, left - 1);
            take = d(rng) < need;
        }
        --left;
        if (take) --need;
        return take;
    }
};

// ── OocCloud::buildNode ──────────────────────────────────────────────────────
//   Recursive DFS octree builder.
//
//   Memory strategy (a node processing M points determines peak RAM):
//   1. The internal-node subsample is extracted by compacting pts IN PLACE
//      (survivors moved to the front, then pts.resize) — no second M-sized
//      "remaining" buffer is allocated.
//   2. The octant partition is a counting sort: pts (M) is scattered once into
//      a single "sorted" buffer (M). Transient peak here is 2× M.
//   3. pts is freed (swap-with-empty) right after the scatter, and "sorted" is
//      freed right after the child slices are cut — so neither survives into the
//      recursion. Without these explicit frees, clear() would keep the capacity
//      alive and drive the root-level peak to ~3× M.
//   4. Node point data is written to outFile_ immediately (writePoints), so the
//      payload never accumulates across nodes.

bool OocCloud::buildNode(PointSet& pts,
                          const float bmin[3], const float bmax[3],
                          int level, int selfIdx)
{
    // Each recursive invocation owns a spatial cell (bmin/bmax) and the points
    // currently assigned to that cell. The function materializes exactly one
    // octree node and then optionally recurses into children.
    //
    // Important invariants:
    // - pts contains only points in this node's bbox.
    // - selfIdx already exists in nodes_ and is the destination descriptor.
    // - node point payload is written to disk immediately, not retained.
    //
    // Come funziona in breve: la funzione riceve TUTTI i punti già assegnati
    // a una cella di spazio (bmin/bmax) e decide se questa cella è una foglia
    // (scrive tutti i punti e basta) oppure un nodo interno (tiene un
    // sottocampione, smista il resto negli 8 sotto-ottanti e richiama se
    // stessa ricorsivamente su ciascuno, level+1). "pts" viene consumato:
    // alla fine della funzione è vuoto, indipendentemente dal ramo preso.
    std::memcpy(nodes_[selfIdx].bmin, bmin, 12);
    std::memcpy(nodes_[selfIdx].bmax, bmax, 12);
    nodes_[selfIdx].level = level;

    const int64_t count = static_cast<int64_t>(pts.size());
    // Foglia se i punti stanno sotto la soglia leafMax oppure se si è già
    // arrivati alla profondità massima maxLevel (cap di sicurezza, evita
    // ricorsione infinita nel caso patologico di punti quasi coincidenti che
    // non si separerebbero mai per bisezione dello spazio).
    // params_ è scritto una sola volta prima che parta qualunque thread di
    // build e da lì in poi è di sola lettura: nessuna sincronizzazione serve.
    bool isLeaf = (count <= static_cast<int64_t>(params_.leafMax) ||
                   level >= static_cast<int>(params_.maxLevel));

    if (isLeaf) {
        // Leaf policy: store every point assigned to this cell as-is.
        // No further subdivision is done either because the node is small
        // enough (count <= leafMax) or max depth has been reached.
        // Caso semplice: nessuno smistamento, nessuna ricorsione, si scrive
        // "pts" così com'è e si esce.
        return writeNodePayload(selfIdx, pts);
    }

    // ── Extract subsample (uniform random selection), compacting in place ────
    // Nodo interno: NON tiene tutti i punti, solo un sottocampione fino a
    // internalMax (es. per il LOD "da lontano" — vedi LodManager).
    // Il campione è scelto con selection sampling uniforme (Algorithm S di
    // Knuth) invece che a stride fisso: i file LiDAR sono ordinati
    // spazialmente (ordine di scansione/traiettoria), quindi "1 punto ogni
    // stride" nell'ordine dell'array campiona regolarmente lungo la
    // traiettoria — artefatti a griglia/moiré nei LOD grossolani, e possibile
    // risonanza con la periodicità del sensore. Il campionamento casuale
    // uniforme rompe questa correlazione restando a passata singola e a
    // memoria costante come lo stride che sostituisce, ma NON è gratis: ogni
    // punto costa un'estrazione da uniform_int_distribution (necessaria per
    // restare unbiased) invece di un semplice confronto, quindi la build è
    // misurabilmente più lenta dello stride puro (vedi benchmark nel commit).
    const int64_t k = std::min<int64_t>(params_.internalMax, count);

    PointSet myPts;
    myPts.stride = pts.stride;
    myPts.reserve(static_cast<size_t>(k));

    // Ottimizzazione RAM: invece di allocare un secondo vettore "remaining"
    // grande quanto pts per i punti non campionati (picco 2× pts, che alla
    // radice sono gigabyte), si COMPATTA pts in place. I punti campionati
    // vanno in myPts; i sopravvissuti vengono spostati in testa a pts stesso
    // (writePos <= i sempre, quindi non si sovrascrive mai un punto non ancora
    // letto). Point3f è POD (trivially copyable): l'assegnazione basta, niente
    // move espliciti. Alla fine pts contiene i soli sopravvissuti in [0,writePos).
    // Algorithm S garantisce che gli indici selezionati escano in ordine
    // crescente in un'unica scansione left-to-right, quindi si intreccia
    // naturalmente con la compattazione in place: ad ogni i, sampler.select()
    // decide se il punto i entra nel campione (myPts) o sopravvive (pts).
    // Il seed della RNG dipende solo da bmin/bmax/level (identità spaziale
    // della cella, NON selfIdx — vedi il commento su nodeSampleRng: lo slot
    // in nodes_[] è conteso fra sotto-alberi concorrenti e può variare da
    // run a run). bbox/level sono invece bit-identici ad ogni run, quindi lo
    // stesso input produce sempre lo stesso campione, indipendentemente da
    // thread count/scheduling.
    std::mt19937_64  rng = nodeSampleRng(bmin, bmax, level);
    SelectionSampler sampler{k, count, rng};

    int64_t writePos = 0;
    for (int64_t i = 0; i < count; ++i) {
        if (sampler.select()) {
            myPts.append(pts, static_cast<size_t>(i));
        } else {
            pts.moveWithin(static_cast<size_t>(writePos++), static_cast<size_t>(i));
        }
    }
    pts.resize(static_cast<size_t>(writePos));
    // pts è ora il nostro unico buffer di lavoro con i punti da ripartire.
    // La sua capacity resta pari a count finché non viene liberato dopo lo
    // scatter in "sorted" più sotto — nessun secondo array grande quanto pts.

    // Write this internal node's representative subsample now; the remainder
    // is what gets spatially repartitioned among children.
    // Il campione del nodo va su disco SUBITO (non aspetta che i figli siano
    // pronti): questo è ciò che permette a loadNodeData() di mostrare questo
    // livello dell'octree indipendentemente da quanto dei figli è caricato.
    if (!writeNodePayload(selfIdx, myPts)) return false;

    // ── Partition surviving points by octant using counting sort (O(N)) ──────
    // Stessa identica idea di binning geometrico vista in buildStreaming
    // (centro della cella corrente -> 3 confronti -> chiave a 3 bit 0..7),
    // qui applicata ricorsivamente ad ogni livello dell'octree: cx/cy/cz sono
    // il centro di QUESTA cella (bmin/bmax), non della bbox globale.
    float cx = (bmin[0] + bmax[0]) * 0.5f;
    float cy = (bmin[1] + bmax[1]) * 0.5f;
    float cz = (bmin[2] + bmax[2]) * 0.5f;

    auto octKey = [cx, cy, cz](const Point3f& p) -> int {
        return ((p.x >= cx) ? 1 : 0)
             | ((p.y >= cy) ? 2 : 0)
             | ((p.z >= cz) ? 4 : 0);
    };

    const int64_t remCount = writePos;   // punti sopravvissuti da ripartire

    // Invece di 8 vector separati (un push_back loop per ottante, con 8
    // riallocazioni indipendenti), si usa un counting sort: prima si contano
    // quanti punti cadono in ciascun ottante (counts[0..7])...
    // Count points per octant. Parallel path keeps per-thread histograms and
    // merges them deterministically.
    // All point counts / offsets / split indices are int64_t: a node can hold
    // billions of points, and the work-split term (n * tid) would overflow a
    // 32-bit int once n × threadCount exceeds 2^31 (e.g. 67M pts × 32 threads).
    int64_t counts[8] = {};
#if defined(_OPENMP)
    const bool useParallelPartition = (!omp_in_parallel() && remCount >= 100000);
    int threadCount = 1;
    std::vector<std::array<int64_t, 8>> localCounts;
    if (remCount > 0 && useParallelPartition) {
        const int maxThreads = std::max(1, omp_get_max_threads());
        localCounts.assign(static_cast<size_t>(maxThreads), std::array<int64_t, 8>{});

#pragma omp parallel
        {
            const int tid = omp_get_thread_num();

#pragma omp single
            threadCount = omp_get_num_threads();

            auto& local = localCounts[static_cast<size_t>(tid)];
            local.fill(0);

            const int64_t n     = remCount;
            const int64_t start = (n * tid) / threadCount;
            const int64_t end   = (n * (tid + 1)) / threadCount;
            for (int64_t idx = start; idx < end; ++idx)
                ++local[octKey(pts.xyz[static_cast<size_t>(idx)])];
        }

        for (int t = 0; t < threadCount; ++t)
            for (int i = 0; i < 8; ++i)
                counts[i] += localCounts[static_cast<size_t>(t)][i];
    } else {
        for (const auto& p : pts.xyz) ++counts[octKey(p)];
    }
#else
    for (const auto& p : pts.xyz) ++counts[octKey(p)];
#endif

    // Prefix-sum → starting offsets.
    // offsets[i] is the first index in sorted[] dedicated to octant i.
    // Together, counts[] and offsets[] are the metadata for counting sort.
    // ...poi, sommando i conteggi in ordine (prefix-sum), si sa già ESATTAMENTE
    // dove inizia il blocco di ogni ottante nell'array finale "sorted" — senza
    // bisogno di riallocare mentre si smista. Es. counts=[3,5,0,2,...] dà
    // offsets=[0,3,8,8,10,...]: l'ottante 2 (vuoto) e l'ottante 3 iniziano
    // allo stesso indice 8.
    int64_t offsets[8]; offsets[0] = 0;
    for (int i = 1; i < 8; ++i) offsets[i] = offsets[i-1] + counts[i-1];

    // Scatter into sorted array
    // Una singola allocazione della dimensione esatta (remCount), poi ogni
    // punto viene scritto direttamente nella sua posizione finale
    // (pos[octKey(p)]++, che avanza dentro il blocco del suo ottante): alla
    // fine "sorted" contiene tutti i punti raggruppati per ottante, pronti
    // per essere tagliati a fette con offsets[i]/counts[i] più sotto.
    // "sorted" mirrors pts' stride, so the scatter below moves each point's
    // attribute bytes to the same destination slot as the point itself.
    PointSet sorted;
    sorted.stride = pts.stride;
    sorted.resize(static_cast<size_t>(remCount));
#if defined(_OPENMP)
    if (remCount > 0) {
        if (useParallelPartition && threadCount > 1) {
            // threadOffsets[t][oct] gives thread t a private contiguous write
            // interval inside octant oct. This removes the need for atomics.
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
                const int64_t n     = remCount;
                const int64_t start = (n * tid) / threadCount;
                const int64_t end   = (n * (tid + 1)) / threadCount;
                for (int64_t idx = start; idx < end; ++idx) {
                    const int key = octKey(pts.xyz[static_cast<size_t>(idx)]);
                    // Point order inside one octant is not semantically
                    // relevant, only the partition boundaries are.
                    sorted.copyFrom(static_cast<size_t>(pos[key]++),
                                    pts, static_cast<size_t>(idx));
                }
            }
        } else {
            int64_t pos[8]; std::copy(offsets, offsets + 8, pos);
            for (size_t i = 0; i < pts.size(); ++i)
                sorted.copyFrom(static_cast<size_t>(pos[octKey(pts.xyz[i])]++), pts, i);
        }
    }
#else
    {
        int64_t pos[8]; std::copy(offsets, offsets + 8, pos);
        for (size_t i = 0; i < pts.size(); ++i)
            sorted.copyFrom(static_cast<size_t>(pos[octKey(pts.xyz[i])]++), pts, i);
    }
#endif
    // pts svuotato in "sorted": libera subito la sua capacity (era grande
    // quanto il conteggio del nodo) invece di trascinarla per tutta la fase
    // figli + ricorsione. release() swappa con vettori vuoti, l'unico modo per
    // restituire davvero la memoria (clear() manterrebbe la capacity).
    pts.release();

    // ── Recurse into non-empty octants ───────────────────────────────────────
    // Struttura di appoggio: raccoglie tutto il necessario per la chiamata
    // ricorsiva di un figlio (indice nodo già allocato, sua bbox, suoi punti)
    // PRIMA di richiamare buildNode, in modo che il ramo parallelo sotto possa
    // lanciare le ricorsioni senza dover rifare questa preparazione.
    struct ChildWork {
        int idx = -1;
        std::array<float, 3> bmin{};
        std::array<float, 3> bmax{};
        PointSet             pts;
    };

    std::vector<ChildWork> children;
    children.reserve(8);

    for (int i = 0; i < 8; ++i) {
        if (counts[i] == 0) continue;   // ottante vuoto: nessun figlio da creare

        ChildWork child;
        // Bbox del figlio i: stessa bisezione a metà vista ovunque, applicata
        // qui alla cella corrente (bmin/bmax, centro cx/cy/cz).
        child.bmin[0] = (i & 1) ? cx : bmin[0];  child.bmax[0] = (i & 1) ? bmax[0] : cx;
        child.bmin[1] = (i & 2) ? cy : bmin[1];  child.bmax[1] = (i & 2) ? bmax[1] : cy;
        child.bmin[2] = (i & 4) ? cz : bmin[2];  child.bmax[2] = (i & 4) ? bmax[2] : cz;

        // I punti del figlio i sono esattamente la fetta [offsets[i], offsets[i]+counts[i])
        // di "sorted" preparata dal counting sort sopra: si copiano in un
        // PointSet indipendente per il figlio, punti e attributi insieme.
        child.pts = sorted.slice(static_cast<size_t>(offsets[i]),
                                 static_cast<size_t>(counts[i]));

        // Child index is allocated before recursion so the parent can store a
        // complete child table (childIdx + childMask) immediately.
        // Si alloca subito l'indice del nodo figlio (childIdx/childMask) così
        // che, anche se la ricorsione qui sotto girasse in parallelo su più
        // thread, il nodo padre "selfIdx" abbia già la sua tabella dei figli
        // completa e coerente prima ancora che i figli vengano popolati.
        // L'allocazione è un solo fetch_add su nodeCursor_: nessun lock, perché
        // nodes_ è già dimensionato al limite superiore e non può riallocare.
        child.idx = newNode(level + 1, child.bmin.data(), child.bmax.data());
        if (child.idx < 0) return false;   // superato il bound sui nodi
        nodes_[selfIdx].childIdx[i] = child.idx;
        nodes_[selfIdx].childMask  |= static_cast<uint8_t>(1 << i);

        children.push_back(std::move(child));
    }

    // I punti sono ora tutti nelle slice dei figli (children[*].pts): "sorted"
    // non serve più. Liberarne subito la capacity (grande quanto il nodo) evita
    // che resti allocata in parallelo alla ricorsione sottostante, che a sua
    // volta rialloca i propri buffer — senza questo swap il picco al livello
    // radice sarebbe sorted(N) + children(N) durante tutta la ricorsione.
    sorted.release();

#if defined(_OPENMP)
    // Ogni figlio è un sotto-albero completamente autonomo (punti propri, bbox
    // propria, nodi propri): l'unico stato condiviso sono i due bump-allocator
    // atomici (nodeCursor_, buildWriteOffset_). Si può quindi emetterlo come
    // task OpenMP a QUALSIASI livello, non solo alla radice.
    //
    // La versione precedente parallelizzava solo con level==0, cioè un unico
    // livello da al massimo 8 rami molto sbilanciati fra loro — e nel percorso
    // streaming quella condizione non era mai vera, perché buildNode vi entra
    // già a SPLIT_DEPTH: di fatto l'intera ricorsione girava su un thread solo.
    // Con i task il work-stealing di OpenMP bilancia da sé rami di dimensioni
    // molto diverse, che è esattamente il caso di una nuvola reale.
    if (children.size() > 1) {
        std::atomic<bool> ok{true};
        const int childLevel = level + 1;

        // Parameters are ordinary variables in OpenMP clauses, including on
        // MSVC, where captured variables are treated as closure members.
        auto spawnChildren = [&](int taskLevel, std::atomic<bool>* taskOk) {
            for (auto& childRef : children) {
                ChildWork* cw = &childRef;
                // Sotto leafMax il figlio sarà una foglia: scrive i suoi punti
                // e basta, lavoro troppo breve perché valga il costo di
                // schedulare un task. Si ricorre inline.
                if (cw->pts.size() <= static_cast<size_t>(params_.leafMax)) {
                    if (!buildNode(cw->pts, cw->bmin.data(), cw->bmax.data(), childLevel, cw->idx))
                        ok.store(false, std::memory_order_relaxed);
                    continue;
                }
#pragma omp task firstprivate(cw, taskLevel, taskOk)
                {
                    // "children" resta vivo fino al taskwait sotto, quindi il
                    // puntatore cw è valido per tutta la durata del task.
                    if (!taskOk->load(std::memory_order_relaxed)
                        || !buildNode(cw->pts, cw->bmin.data(), cw->bmax.data(),
                                      taskLevel, cw->idx))
                        taskOk->store(false, std::memory_order_relaxed);
                }
            }
#pragma omp taskwait
        };

        if (omp_in_parallel()) {
            // Un team esiste già (altro sotto-albero, o il ciclo sui settori di
            // buildStreaming): ci si limita a generare task al suo interno.
            spawnChildren(childLevel, &ok);
        } else {
            // Radice della build: il team va creato qui e non attorno alla
            // chiamata radice, così il counting sort qui sopra — il più grosso
            // dell'intero albero — resta data-parallelo su tutti i core.
#pragma omp parallel num_threads(builderThreadCount())
            {
#pragma omp single
                spawnChildren(childLevel, &ok);
            }
        }
        return ok.load(std::memory_order_relaxed);
    }
#endif

    // Caso sequenziale (figlio unico, o build senza OpenMP): ricorsione DFS
    // classica, un figlio alla volta, stesso identico corpo della funzione.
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

bool OocCloud::build(const QString& outPath, PointSet pts,
                     const OocBuildParams& params,
                     const OocSourceInfo& src)
{
    if (pts.empty()) { qWarning() << "OocCloud::build: empty point set"; return false; }

    // Validated before anything is allocated or written: an invalid pair would
    // otherwise only surface as a corrupted node table part-way through.
    QString paramErr;
    if (!validateBuildParams(params, &paramErr)) {
        qWarning() << "OocCloud::build: invalid build parameters —" << paramErr;
        return false;
    }
    params_ = params;

    // The attribute stride is a property of the source, and every downstream
    // offset computation assumes the two agree. Checked here rather than
    // trusted: a mismatch would not corrupt the file visibly — it would produce
    // an attribute stream that reads as plausible garbage.
    if (pts.stride != src.attrRecordStride()) {
        qWarning() << "OocCloud::build: point set stride" << pts.stride
                   << "does not match source info stride" << src.attrRecordStride();
        return false;
    }

    // ── Compute global AABB ──────────────────────────────────────────────────
    float bmin[3] = {pts.xyz[0].x, pts.xyz[0].y, pts.xyz[0].z};
    float bmax[3] = {pts.xyz[0].x, pts.xyz[0].y, pts.xyz[0].z};

#if defined(_OPENMP)
    if (pts.size() >= 200000) {
        // Parallel reduction over point chunks:
        // each thread computes a local AABB, then locals are merged.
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
                const auto& p = pts.xyz[static_cast<size_t>(i)];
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
        for (const auto& p : pts.xyz) {
            bmin[0] = std::min(bmin[0], p.x); bmax[0] = std::max(bmax[0], p.x);
            bmin[1] = std::min(bmin[1], p.y); bmax[1] = std::max(bmax[1], p.y);
            bmin[2] = std::min(bmin[2], p.z); bmax[2] = std::max(bmax[2], p.z);
        }
    }
#else
    for (const auto& p : pts.xyz) {
        bmin[0] = std::min(bmin[0], p.x); bmax[0] = std::max(bmax[0], p.x);
        bmin[1] = std::min(bmin[1], p.y); bmax[1] = std::max(bmax[1], p.y);
        bmin[2] = std::min(bmin[2], p.z); bmax[2] = std::max(bmax[2], p.z);
    }
#endif
    for (int k = 0; k < 3; ++k) { bmin[k] -= 0.001f; bmax[k] += 0.001f; }

    beginOutput(src, pts.size(), bmin, bmax);

    qInfo() << "Building octree for" << pts.size() << "points"
            << "(internalMax=" << params_.internalMax
            << "leafMax=" << params_.leafMax
            << "maxLevel=" << params_.maxLevel << ")...";

    // ── Pre-allocate output file with placeholder header + node block ────────
    // Reserve space for an upper-bound number of nodes so we can seek back
    // and write real NodeDescs after recursion fills them in.
    const uint64_t totalPts = pts.size();
    // treeNodeBound() is now a distribution-independent upper bound (≥ the real
    // node count for ANY input), so a single value drives the file pre-allocation,
    // the nodes_ reservation (no mid-build reallocation under OpenMP), and the
    // end-of-build safety check.
    uint64_t maxNodes = std::max(treeNodeBound(static_cast<int64_t>(totalPts), 0, params_),
                                 uint64_t{1024});

    const uint64_t dataBase = metadataBlockBytes(maxNodes);

    // Pre-sizing the file to dataBase reserves the header + node table +
    // attribute table region as zeroed bytes in one syscall.
    QString openErr;
    if (!openOutput(outPath, dataBase, &openErr)) {
        qWarning() << openErr;
        return false;
    }

    // ── Build octree, writing node data directly to the output file ──────────
    // nodes_ is *sized* (not merely reserved) to the upper bound: builder threads
    // claim slots with an atomic increment, so no push_back can reallocate the
    // table while another thread holds a reference into it. attrNodes_ is sized
    // alongside it and addressed by the same index.
    nodes_.assign(static_cast<size_t>(maxNodes), NodeDesc{});
    if (attrStride_) attrNodes_.assign(static_cast<size_t>(maxNodes), NodeAttrDesc{});
    nodeCursor_.store(0, std::memory_order_relaxed);
    buildFailed_.store(false, std::memory_order_relaxed);

    reserveRegions(dataBase, totalPts);

    const int rootIdx = newNode(0, bmin, bmax);
    // Root call owns the full point set and recursively emits the complete
    // octree payload to disk.
    bool ok = (rootIdx == 0) && buildNode(pts, bmin, bmax, 0, rootIdx);

    if (buildFailed_.load(std::memory_order_relaxed)) {
        qWarning() << "Node count exceeded estimate:" << nodeCursor_.load() << ">" << maxNodes;
        closeOutput();
        return false;
    }
    if (!ok) {
        qWarning() << "buildNode failed (I/O error?)";
        closeOutput();
        return false;
    }

    // Trim the tables down to what was actually used before serializing them.
    const uint64_t realNodeCount = nodeCursor_.load(std::memory_order_relaxed);
    nodes_.resize(static_cast<size_t>(realNodeCount));
    if (attrStride_) attrNodes_.resize(static_cast<size_t>(realNodeCount));

    qInfo() << "  Nodes:" << realNodeCount
            << "  Written:" << attrRegionEnd_ / (1024*1024) << "MB";

    QString finErr;
    if (!finalizeOutput(outPath, &finErr)) { qWarning() << finErr; return false; }
    return true;
}

// ── Spill files ──────────────────────────────────────────────────────────────
//   buildStreaming's temporary files: each Point3f followed by its attribute
//   record, interleaved, in the order the points arrived.

// Reads a spill back into memory and deletes it. Dropping each spill as soon
// as it is consumed keeps spill and output from both being full-size on disk.
static bool loadSpill(const QString& path, uint32_t attrStride, PointSet& out)
{
    const size_t recLen = sizeof(Point3f) + attrStride;
    out.stride = attrStride;

    std::ifstream sf(path.toStdString(), std::ios::binary);
    if (!sf) return false;
    sf.seekg(0, std::ios::end);
    const size_t nRec = static_cast<size_t>(sf.tellg()) / recLen;
    sf.seekg(0);
    out.resize(nRec);

    // In blocks: a whole-file raw buffer would be a second copy of the cell,
    // the very peak the streaming build exists to avoid.
    constexpr size_t READ_RECS = 1u << 16;
    std::vector<uint8_t> raw(READ_RECS * recLen);
    for (size_t done = 0; done < nRec; ) {
        const size_t chunk = std::min(READ_RECS, nRec - done);
        sf.read(reinterpret_cast<char*>(raw.data()),
                static_cast<std::streamsize>(chunk * recLen));
        if (static_cast<size_t>(sf.gcount()) != chunk * recLen) return false;
        for (size_t i = 0; i < chunk; ++i) {
            const uint8_t* rec = raw.data() + i * recLen;
            std::memcpy(&out.xyz[done + i], rec, sizeof(Point3f));
            if (attrStride)
                std::memcpy(out.attrAt(done + i), rec + sizeof(Point3f), attrStride);
        }
        done += chunk;
    }
    sf.close();
    std::remove(path.toStdString().c_str());
    return true;
}

// Whether a cell can be built by loading it whole: its buildNode peak (2× its
// records, see buildNode) fits the budget, or it will be a leaf anyway — a
// leaf is written as one block, so splitting it on disk would change the tree.
static bool loadableCell(int64_t count, int level, int64_t memBudget,
                         uint32_t attrStride, const OocBuildParams& p)
{
    const int64_t peak = count * 2 * static_cast<int64_t>(sizeof(Point3f) + attrStride);
    return peak <= memBudget
        || count <= static_cast<int64_t>(p.leafMax)
        || level >= static_cast<int>(p.maxLevel);
}

// ── OocCloud::buildNodeFromSpill ─────────────────────────────────────────────
//   buildNode for a cell whose points stay in a spill file.
//
//   buildStreaming's fixed 64-sector split bounds a sector only on evenly
//   spread data. Real scans are not: on a 1.28 B-point survey one sector held
//   27.5% of the cloud — 14.8 GB to load, twice that in the counting sort, on
//   a 16 GB machine. A cell over the budget is therefore split on disk, one
//   level at a time, until every piece fits.
//
//   One sequential pass does what buildNode does in memory, in the same order:
//   Algorithm S with the same seed picks the node's sample, and the survivors
//   are appended to 8 child spills in read order, which is the same stable
//   octant partition the counting sort produces. The subtree written is the
//   one an in-memory build would write; only the peak RAM differs.
bool OocCloud::buildNodeFromSpill(const QString& spillPath, int64_t count,
                                  const float bmin[3], const float bmax[3],
                                  int level, int selfIdx, int64_t memBudget,
                                  PointSet* skim, int64_t skimCount)
{
    const uint32_t stride = attrStride_;
    const size_t   recLen = sizeof(Point3f) + stride;
    if (!skim) skimCount = 0;

    // Both samplers are seeded from the cell, as buildSector's quota draw and
    // buildNode's own draw are: two generators, same seed, same sequence.
    const int64_t    n = count - skimCount;
    const int64_t    k = std::min<int64_t>(params_.internalMax, n);
    std::mt19937_64  skimRng = nodeSampleRng(bmin, bmax, level);
    SelectionSampler skimSampler{skimCount, count, skimRng};
    std::mt19937_64  rng = nodeSampleRng(bmin, bmax, level);
    SelectionSampler sampler{k, n, rng};

    const float cx = (bmin[0] + bmax[0]) * 0.5f;
    const float cy = (bmin[1] + bmax[1]) * 0.5f;
    const float cz = (bmin[2] + bmax[2]) * 0.5f;

    PointSet myPts;
    myPts.stride = stride;
    myPts.reserve(static_cast<size_t>(k));

    auto childPath = [&](int i) { return spillPath + QString(".%1").arg(i); };
    std::array<std::ofstream, 8>        childFiles;
    std::array<std::vector<uint8_t>, 8> childBufs;
    std::array<int64_t, 8>              childCounts{};
    constexpr size_t FLUSH_BYTES = 1u << 20;

    auto flushChild = [&](int i) -> bool {
        auto& b = childBufs[static_cast<size_t>(i)];
        if (b.empty()) return true;
        auto& f = childFiles[static_cast<size_t>(i)];
        if (!f.is_open())
            f.open(childPath(i).toStdString(), std::ios::binary | std::ios::trunc);
        f.write(reinterpret_cast<const char*>(b.data()), static_cast<std::streamsize>(b.size()));
        b.clear();
        return static_cast<bool>(f);
    };

    {
        std::ifstream in(spillPath.toStdString(), std::ios::binary);
        if (!in) return false;

        constexpr size_t READ_RECS = 1u << 16;
        std::vector<uint8_t> raw(READ_RECS * recLen);
        for (int64_t done = 0; done < count; ) {
            const size_t chunk = static_cast<size_t>(
                std::min<int64_t>(static_cast<int64_t>(READ_RECS), count - done));
            in.read(reinterpret_cast<char*>(raw.data()),
                    static_cast<std::streamsize>(chunk * recLen));
            if (static_cast<size_t>(in.gcount()) != chunk * recLen) return false;

            for (size_t r = 0; r < chunk; ++r) {
                const uint8_t* rec = raw.data() + r * recLen;
                Point3f p;
                std::memcpy(&p, rec, sizeof(Point3f));

                PointSet* taken = nullptr;
                if (skim && skimSampler.select()) taken = skim;
                else if (sampler.select())        taken = &myPts;
                if (taken) {
                    taken->xyz.push_back(p);
                    if (stride)
                        taken->attr.insert(taken->attr.end(), rec + sizeof(Point3f), rec + recLen);
                    continue;
                }

                const int oct = ((p.x >= cx) ? 1 : 0)
                              | ((p.y >= cy) ? 2 : 0)
                              | ((p.z >= cz) ? 4 : 0);
                auto& b = childBufs[static_cast<size_t>(oct)];
                b.insert(b.end(), rec, rec + recLen);
                ++childCounts[static_cast<size_t>(oct)];
                if (b.size() >= FLUSH_BYTES && !flushChild(oct)) return false;
            }
            done += static_cast<int64_t>(chunk);
        }
    }
    for (int i = 0; i < 8; ++i) {
        if (!flushChild(i)) return false;
        auto& f = childFiles[static_cast<size_t>(i)];
        if (f.is_open()) {
            f.close();
            if (!f) return false;
        }
    }
    std::remove(spillPath.toStdString().c_str());

    qInfo() << "    split on disk: level" << level << count << "pts ->"
            << childCounts[0] << childCounts[1] << childCounts[2] << childCounts[3]
            << childCounts[4] << childCounts[5] << childCounts[6] << childCounts[7];

    if (!writeNodePayload(selfIdx, myPts)) return false;

    // Children are allocated before any is built, as in buildNode, so the
    // child table is complete whatever happens below.
    int childIdx[8];
    float childMin[8][3], childMax[8][3];
    for (int i = 0; i < 8; ++i) {
        childIdx[i] = -1;
        if (childCounts[static_cast<size_t>(i)] == 0) continue;
        childMin[i][0] = (i & 1) ? cx : bmin[0];  childMax[i][0] = (i & 1) ? bmax[0] : cx;
        childMin[i][1] = (i & 2) ? cy : bmin[1];  childMax[i][1] = (i & 2) ? bmax[1] : cy;
        childMin[i][2] = (i & 4) ? cz : bmin[2];  childMax[i][2] = (i & 4) ? bmax[2] : cz;
        childIdx[i] = newNode(level + 1, childMin[i], childMax[i]);
        if (childIdx[i] < 0) return false;
        nodes_[selfIdx].childIdx[i] = childIdx[i];
        nodes_[selfIdx].childMask  |= static_cast<uint8_t>(1 << i);
    }

    for (int i = 0; i < 8; ++i) {
        if (childIdx[i] < 0) continue;
        const int64_t c = childCounts[static_cast<size_t>(i)];
        if (loadableCell(c, level + 1, memBudget, stride, params_)) {
            PointSet pts;
            if (!loadSpill(childPath(i), stride, pts)) return false;
            if (!buildNode(pts, childMin[i], childMax[i], level + 1, childIdx[i])) return false;
        } else if (!buildNodeFromSpill(childPath(i), c, childMin[i], childMax[i],
                                       level + 1, childIdx[i], memBudget, nullptr, 0)) {
            return false;
        }
    }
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
                              QString* error,
                              const OocBuildParams& params,
                              const OocSourceInfo& src)
{
    // Validated up front: the streaming path writes 64 sector temp files before
    // it would otherwise discover a bad parameter pair, and that work would all
    // have to be thrown away.
    QString paramErr;
    if (!validateBuildParams(params, &paramErr)) {
        if (error) *error = "Invalid build parameters: " + paramErr;
        return false;
    }
    params_ = params;

    // Streaming build avoids storing the full cloud in RAM:
    // - pass 1 bins streamed batches into temporary sector files,
    // - pass 2 processes each sector independently via buildNode.

    // ── Bbox with safety margin ──────────────────────────────────────────────
    // bmin/bmax arrivano da CloudReader::peekBbox (letti dall'header del file,
    // senza aprire i punti): il margine di 0.001 evita che un punto esattamente
    // sul bordo della bbox finisca fuori per un errore di arrotondamento float.
    float bmin[3] = { rawBmin[0]-0.001f, rawBmin[1]-0.001f, rawBmin[2]-0.001f };
    float bmax[3] = { rawBmax[0]+0.001f, rawBmax[1]+0.001f, rawBmax[2]+0.001f };
    // Centro geometrico della bbox: è il piano di taglio che divide lo spazio
    // nei primi 8 ottanti (livello 0 dell'octree, oct0).
    const float cx0 = (bmin[0]+bmax[0])*0.5f;
    const float cy0 = (bmin[1]+bmax[1])*0.5f;
    const float cz0 = (bmin[2]+bmax[2])*0.5f;

    // 2-level split → 64 sectors.
    // For a 1.28 B-point cloud: each sector ≈ 20 M pts = 320 MB.
    // Peak RAM per sector ≈ 2× sector size (pts + sorted transient in buildNode) ≈ 640 MB.
    // This is ~8× less than the original 8-sector approach (2.56 GB per sector).
    // In pratica: invece di dividere lo spazio una volta sola in 8 parti (8^1),
    // lo si divide due volte (8^2 = 64): ogni ottante di livello 0 viene a sua
    // volta tagliato in 8 sotto-ottanti. Più sono i settori, più piccolo (e
    // quindi più economico in RAM) è ciascun pezzo da costruire nel pass 2.
    constexpr int SPLIT_DEPTH = 2;    // buildNode partirà da questo livello dell'octree
    constexpr int SECT_COUNT  = 64;   // 8^2 settori totali
    constexpr int WRITE_BUF   = 8192; // punti accumulati in RAM prima di scrivere su disco

    // ── Sector record layout ─────────────────────────────────────────────────
    //   A sector file stores points and attributes INTERLEAVED — 16 bytes of
    //   Point3f followed by attrStride bytes of attributes, per point — rather
    //   than as two parallel files. The spill exists only to survive until pass
    //   2, and pass 2 reads a sector back in full; interleaving keeps it to one
    //   file handle, one write path and one sequential read per sector, and
    //   makes it structurally impossible for a sector's two streams to end up
    //   with different lengths after a partial write.
    const uint32_t attrStride = src.attrRecordStride();
    const size_t   sectRecLen = sizeof(Point3f) + attrStride;

    // ── Precompute level-1 sub-centers for each of the 8 level-0 octants ────
    // Used to bin each point to the correct level-1 sub-octant (oct1) given
    // that it already belongs to a level-0 octant (oct0).
    // Per ognuno degli 8 ottanti di livello 0 si calcola qui il SUO centro
    // (cx1/cy1/cz1), cioè il piano di taglio che lo suddivide ulteriormente
    // negli 8 sotto-ottanti di livello 1. Calcolarli una volta sola fuori dal
    // ciclo sui punti evita di rifare questa geometria per ogni punto letto.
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
    // Cartella temporanea accanto al .ooc finale (stesso filesystem, per
    // evitare copie cross-device quando più avanti si leggono/scrivono i
    // settori). Viene ripulita automaticamente alla distruzione di tmpDir.
    QString tmpTemplate = QFileInfo(outPath).absolutePath() + "/.ooc_tmp_XXXXXX";
    QTemporaryDir tmpDir(tmpTemplate);
    if (!tmpDir.isValid()) {
        if (error) *error = "Cannot create temp directory next to " + outPath;
        return false;
    }

    // ── Open 64 sector temp files ────────────────────────────────────────────
    // Un file temporaneo per settore (sect.bin, sect in 0..63): qui i punti
    // verranno smistati per zona geografica durante il pass 1, prima ancora
    // di sapere quanti punti finiranno in ciascun settore.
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

    // Un piccolo buffer in RAM per settore (max WRITE_BUF record): i punti si
    // accumulano qui e vengono scritti su disco a blocchi, invece che con una
    // write() per ogni singolo punto (I/O molto più efficiente). I buffer sono
    // byte grezzi perché un record di settore è punto + attributi insieme.
    std::vector<std::vector<uint8_t>> sectBufs(SECT_COUNT);
    for (auto& b : sectBufs) b.reserve(WRITE_BUF * sectRecLen);

    // Accoda un record (punto + i suoi attributi) al buffer del settore s.
    auto pushRecord = [sectRecLen, attrStride](std::vector<uint8_t>& buf,
                                               const PointSet& batch, size_t i) {
        const size_t at = buf.size();
        buf.resize(at + sectRecLen);
        std::memcpy(buf.data() + at, &batch.xyz[i], sizeof(Point3f));
        if (attrStride)
            std::memcpy(buf.data() + at + sizeof(Point3f), batch.attrAt(i), attrStride);
    };

    // Svuota il buffer del settore s scrivendolo in coda al suo file temp.
    auto flushSector = [&](int s) {
        auto& b = sectBufs[s];
        if (!b.empty()) {
            sectFiles[s].write(reinterpret_cast<const char*>(b.data()),
                               static_cast<std::streamsize>(b.size()));
            b.clear();
        }
    };

    // ── Pass 1: stream file, bin each point to one of 64 sector files ────────
    // sectCounts[i] tracks points landed in sector i; used after pass 1 to
    // derive a tight per-sector node-count bound without re-reading files.
    // Qui avviene lo "streaming" vero e proprio: readerFn (definito in
    // main.cpp, importWithProgress) invoca CloudReader::read, che a sua volta
    // legge il file sorgente a blocchi (es. 65536 punti alla volta per il LAS,
    // vedi CloudReader.cpp) e chiama QUESTA lambda una volta per blocco.
    // Non si aspetta mai di avere tutto il file in memoria: ogni batch che
    // arriva viene smistato subito nei buffer di settore e poi scartato.
    int64_t totalN = 0;
    bool    strideMismatch = false;
    std::vector<int64_t> sectCounts(SECT_COUNT, 0);
    bool readOk = readerFn(
        [&](PointSet&& batch, int64_t /*total*/) {
            // A batch whose stride disagrees with the header being written would
            // desynchronise every attribute record after it. Refusing the whole
            // build is the only safe response — there is no partial recovery
            // from a stream that has already been binned.
            if (batch.stride != attrStride) {
                qWarning() << "buildStreaming: reader emitted stride" << batch.stride
                           << "but source declares" << attrStride << "— aborting";
                strideMismatch = true;
                return;
            }
#if defined(_OPENMP)
            if (batch.empty()) return;

            // Sopra i 200k punti conviene smistare il batch in parallelo con
            // OpenMP (sotto); per batch piccoli l'overhead dei thread non
            // varrebbe la pena, quindi si fa il ciclo semplice qui sotto.
            const bool useParallelBatch = (!omp_in_parallel() && batch.size() >= 200000);
            if (!useParallelBatch) {
                for (size_t i = 0; i < batch.size(); ++i) {
                    const Point3f& p = batch.xyz[i];
                    // Two-level octant coding:
                    // oct0 = top-level octant in global bbox,
                    // oct1 = sub-octant inside that oct0 cell,
                    // sect = unique sector id in [0,63].
                    // Per ogni punto: 3 confronti (x,y,z vs il centro cx0/cy0/cz0)
                    // producono un numero a 3 bit (0..7) che identifica l'ottante
                    // di livello 0; poi altri 3 confronti contro il centro DEL
                    // SUO ottante (cx1[oct0] ecc., precalcolati sopra) danno il
                    // sotto-ottante di livello 1. Combinando i due si ottiene
                    // l'indice di settore univoco 0..63: è la stessa identica
                    // suddivisione spaziale che l'octree userà per i nodi.
                    int oct0 = ((p.x >= cx0)?1:0) | ((p.y >= cy0)?2:0) | ((p.z >= cz0)?4:0);
                    int oct1 = ((p.x >= cx1[oct0])?1:0)
                             | ((p.y >= cy1[oct0])?2:0)
                             | ((p.z >= cz1[oct0])?4:0);
                    int sect = oct0 * 8 + oct1;
                    // Il punto va nel buffer del SUO settore (non in un buffer
                    // condiviso): buffer pieno -> flush su disco -> libera RAM.
                    pushRecord(sectBufs[sect], batch, i);
                    if (sectBufs[sect].size() >= WRITE_BUF * sectRecLen)
                        flushSector(sect);
                    ++sectCounts[sect];
                    ++totalN;
                }
                return;
            }

            // Versione parallela dello stesso identico binning: il batch viene
            // diviso in fette contigue, una per thread (start/end), ognuno
            // classifica i "suoi" punti in bin LOCALI (tlsBufs/tlsCounts) per
            // evitare che più thread scrivano nello stesso sectBufs[sect]
            // contemporaneamente (nessun lock necessario durante il calcolo).
            const int64_t n = static_cast<int64_t>(batch.size());
            const int threadCount = std::max(1, omp_get_max_threads());
            std::vector<std::array<std::vector<uint8_t>, SECT_COUNT>> tlsBufs(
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

                // Stessa logica di classificazione oct0/oct1/sect di sopra,
                // ma scritta nei bin privati di questo thread.
                for (int64_t idx = start; idx < end; ++idx) {
                    const auto& p = batch.xyz[static_cast<size_t>(idx)];
                    int oct0 = ((p.x >= cx0)?1:0) | ((p.y >= cy0)?2:0) | ((p.z >= cz0)?4:0);
                    int oct1 = ((p.x >= cx1[oct0])?1:0)
                             | ((p.y >= cy1[oct0])?2:0)
                             | ((p.z >= cz1[oct0])?4:0);
                    int sect = oct0 * 8 + oct1;
                    // Thread-local bins prevent contention during heavy ingest.
                    pushRecord(localBufs[sect], batch, static_cast<size_t>(idx));
                    ++localCnts[sect];
                }
            }

            // Dopo la regione parallela (tutti i thread hanno finito): si
            // riportano i bin locali di ciascun thread nei buffer di settore
            // condivisi, un settore alla volta, con lo stesso flush-su-soglia
            // usato nel ramo sequenziale sopra.
            for (int t = 0; t < threadCount; ++t) {
                for (int sect = 0; sect < SECT_COUNT; ++sect) {
                    auto& tls = tlsBufs[static_cast<size_t>(t)][sect];
                    if (!tls.empty()) {
                        auto& dst = sectBufs[sect];
                        dst.insert(dst.end(), tls.begin(), tls.end());
                        if (dst.size() >= WRITE_BUF * sectRecLen)
                            flushSector(sect);
                    }
                    const int64_t c = tlsCounts[static_cast<size_t>(t)][sect];
                    sectCounts[sect] += c;
                    totalN += c;
                }
            }
#else
            for (size_t i = 0; i < batch.size(); ++i) {
                const Point3f& p = batch.xyz[i];
                int oct0 = ((p.x >= cx0)?1:0) | ((p.y >= cy0)?2:0) | ((p.z >= cz0)?4:0);
                int oct1 = ((p.x >= cx1[oct0])?1:0)
                         | ((p.y >= cy1[oct0])?2:0)
                         | ((p.z >= cz1[oct0])?4:0);
                int sect = oct0 * 8 + oct1;
                pushRecord(sectBufs[sect], batch, i);
                if (sectBufs[sect].size() >= WRITE_BUF * sectRecLen)
                    flushSector(sect);
                ++sectCounts[sect];
                ++totalN;
            }
#endif
        },
        error);

    if (!readOk) return false;
    if (strideMismatch) {
        if (error) *error = "Reader emitted attribute records of the wrong size";
        return false;
    }

    // Fine del pass 1: si svuotano gli ultimi buffer parziali rimasti in RAM
    // (quelli che non avevano ancora raggiunto WRITE_BUF) e si chiudono i 64
    // file temporanei. A questo punto TUTTI i punti del file sorgente sono
    // già su disco, smistati per settore geografico, e la RAM occupata dai
    // buffer viene rilasciata: si può passare al pass 2 senza avere più
    // l'intera nuvola (né una sua frazione consistente) in memoria.
    for (int i = 0; i < SECT_COUNT; ++i) { flushSector(i); sectFiles[i].close(); }
    sectBufs.clear();
    sectBufs.shrink_to_fit();

    qInfo() << "buildStreaming: binned" << totalN << "pts into" << SECT_COUNT << "sectors";

    // ── Setup output file (placeholder header + node block) ──────────────────
    beginOutput(src, static_cast<uint64_t>(totalN), bmin, bmax);

    // Compute maxNodes from actual per-sector point counts using treeNodeBound(),
    // which is a distribution-independent upper bound (≥ real node count for ANY
    // input). One value drives the file pre-allocation, the nodes_ reservation
    // (no mid-build reallocation under OpenMP), and the end-of-build safety check.
    // skeleton nodes = root(1) + 8 oct0 nodes + up to SECT_COUNT sector roots.
    // Ora che si conosce sectCounts[] (quanti punti sono finiti in ciascun
    // settore, contati durante il pass 1), si può stimare quanti nodi
    // dell'octree serviranno IN TOTALE, sommando il limite per ogni singolo
    // settore (ognuno verrà costruito come un sotto-octree indipendente nel
    // pass 2) più i nodi "scheletro" (root + 8 nodi di livello 1).
    uint64_t maxNodes = 1 + 8 + static_cast<uint64_t>(SECT_COUNT);
    for (int i = 0; i < SECT_COUNT; ++i)
        maxNodes += treeNodeBound(sectCounts[i], SPLIT_DEPTH, params_);
    maxNodes = std::max(maxNodes, uint64_t{4096});
    const uint64_t dataBase = metadataBlockBytes(maxNodes);

    // Pre-sizing to dataBase reserves the header + node table + attribute table
    // as zeroed bytes in one syscall.
    if (!openOutput(outPath, dataBase, error))
        return false;

    // nodes_ is *sized* to the upper bound, not merely reserved: sector threads
    // claim slots with an atomic increment on nodeCursor_, so no push_back can
    // reallocate the table underneath a thread holding a NodeDesc reference.
    nodes_.assign(static_cast<size_t>(maxNodes), NodeDesc{});
    if (attrStride_) attrNodes_.assign(static_cast<size_t>(maxNodes), NodeAttrDesc{});
    nodeCursor_.store(0, std::memory_order_relaxed);
    buildFailed_.store(false, std::memory_order_relaxed);

    reserveRegions(dataBase, static_cast<uint64_t>(totalN));

    // ── Allocate root (level 0) and 8 level-1 intermediate nodes ─────────────
    // Root e nodi di livello 1 sono lo "scheletro" fisso dell'octree finale:
    // corrispondono esattamente alla stessa griglia oct0/oct1 usata per
    // smistare i punti nel pass 1 (per questo la geometria coincide bit a bit
    // con quella calcolata sopra per il binning).
    const int rootIdx = newNode(0, bmin, bmax);

    // Bbox di ogni ottante di livello 0 e di ognuno dei 64 settori: precalcolate
    // qui una volta sola perché il ciclo parallelo qui sotto visita i settori in
    // ordine di dimensione, non in ordine oct0/oct1, e non può quindi ricavarle
    // per annidamento come faceva la versione sequenziale.
    float oct0Bmin[8][3], oct0Bmax[8][3];
    float sectBmin[SECT_COUNT][3], sectBmax[SECT_COUNT][3];
    int   oct0NodeIdx[8];
    for (int oct0 = 0; oct0 < 8; ++oct0) {
        float* b1min = oct0Bmin[oct0];
        float* b1max = oct0Bmax[oct0];
        b1min[0]=(oct0&1)?cx0:bmin[0]; b1max[0]=(oct0&1)?bmax[0]:cx0;
        b1min[1]=(oct0&2)?cy0:bmin[1]; b1max[1]=(oct0&2)?bmax[1]:cy0;
        b1min[2]=(oct0&4)?cz0:bmin[2]; b1max[2]=(oct0&4)?bmax[2]:cz0;
        oct0NodeIdx[oct0] = newNode(1, b1min, b1max);

        for (int oct1 = 0; oct1 < 8; ++oct1) {
            const int s = oct0 * 8 + oct1;
            sectBmin[s][0]=(oct1&1)?cx1[oct0]:b1min[0]; sectBmax[s][0]=(oct1&1)?b1max[0]:cx1[oct0];
            sectBmin[s][1]=(oct1&2)?cy1[oct0]:b1min[1]; sectBmax[s][1]=(oct1&2)?b1max[1]:cy1[oct0];
            sectBmin[s][2]=(oct1&4)?cz1[oct0]:b1min[2]; sectBmax[s][2]=(oct1&4)?b1max[2]:cz1[oct0];
        }
    }
    if (buildFailed_.load(std::memory_order_relaxed)) {
        closeOutput();
        if (error) *error = "Node budget exhausted allocating the skeleton";
        return false;
    }

    // ── Pass 2: build the 64 sector subtrees, in parallel ────────────────────
    //
    // Ogni settore è un sotto-octree del tutto indipendente: i suoi punti (un
    // file temporaneo), la sua bbox, i suoi nodi. L'unico stato condiviso sono i
    // due bump-allocator atomici (nodeCursor_, buildWriteOffset_), quindi i
    // settori possono essere costruiti simultaneamente. Prima venivano fatti uno
    // alla volta, ed era il collo di bottiglia principale dell'intera build.
    //
    // Il limite NON è il numero di core ma la RAM: un settore in costruzione
    // occupa circa 2× i byte dei suoi punti (copia di lavoro più buffer di
    // scatter del counting sort — vedi il blocco di commento sopra buildNode).
    // I settori vengono perciò ammessi a ondate, il cui picco combinato resta
    // dentro una frazione della memoria che il sistema dichiara libera ORA.

    constexpr double  MEMORY_SAFETY_FACTOR   = 0.5;             // stessa quota di CloudReader::shouldUseStreaming
    constexpr int64_t FALLBACK_BUDGET_BYTES  = 1'000'000'000LL; // usato solo se la query al SO fallisce
    // Un punto in lavorazione pesa ora 16 B di geometria PIÙ i suoi attributi, e
    // il counting sort ne tiene due copie: senza contare lo stride il budget
    // sottostimerebbe il picco di un fattore 3-5 su un LAS con record da 34 B,
    // ammettendo troppi settori per ondata e mandando in swap la macchina.
    const int64_t PEAK_BYTES_PER_POINT =
        2 * (static_cast<int64_t>(sizeof(Point3f)) + static_cast<int64_t>(attrStride));

    const int64_t availMem  = CloudReader::availableSystemMemoryBytes();
    int64_t memBudget = (availMem > 0)
        ? static_cast<int64_t>(static_cast<double>(availMem) * MEMORY_SAFETY_FACTOR)
        : FALLBACK_BUDGET_BYTES;
    // Replaces the measured budget, so the on-disk split below can be exercised
    // on a small file and compared against the in-memory build of the same one.
    if (const char* mb = std::getenv("OOC_BUILD_MEM_BUDGET_MB"))
        memBudget = std::max<int64_t>(1, std::atoll(mb)) * 1024 * 1024;

    const int maxThreads = builderThreadCount();

    // Settori non vuoti, dal più grande al più piccolo: avviare per primi i
    // pezzi lunghi accorcia la coda finale in cui pochi thread lavorano ancora.
    // Un settore che da solo sfora il budget non viene caricato: lo divide su
    // disco buildNodeFromSpill, prima delle ondate (vedi sotto).
    std::vector<int> order, outOfCore;
    order.reserve(SECT_COUNT);
    for (int s = 0; s < SECT_COUNT; ++s) {
        if (sectCounts[s] == 0) continue;
        if (loadableCell(sectCounts[s], SPLIT_DEPTH, memBudget, attrStride, params_))
            order.push_back(s);
        else
            outOfCore.push_back(s);
    }
    std::sort(order.begin(), order.end(),
              [&](int a, int b) { return sectCounts[a] > sectCounts[b]; });

    // Packing goloso in ondate: si aggiunge un settore a quella corrente finché
    // ci sta nel budget e non si superano i thread disponibili. Un settore che
    // da solo sfora il budget forma un'ondata singola — va costruito comunque,
    // esattamente come faceva la versione sequenziale.
    std::vector<std::vector<int>> waves;
    {
        std::vector<int> cur;
        int64_t curBytes = 0;
        for (int s : order) {
            const int64_t need = sectCounts[s] * PEAK_BYTES_PER_POINT;
            if (!cur.empty()
                && (curBytes + need > memBudget || static_cast<int>(cur.size()) >= maxThreads)) {
                waves.push_back(std::move(cur));
                cur.clear();
                curBytes = 0;
            }
            cur.push_back(s);
            curBytes += need;
        }
        if (!cur.empty()) waves.push_back(std::move(cur));
    }

    qInfo() << "buildStreaming pass 2:" << outOfCore.size() << "sector(s) split on disk,"
            << order.size() << "sectors in"
            << waves.size() << "wave(s), budget" << memBudget / (1024*1024)
            << "MB," << maxThreads << "threads";

    // Campione per settore: serve ai nodi intermedi, assemblati in seriale più
    // sotto. Raccoglierlo qui evita di rileggere i file di settore.
    //
    // I punti campionati vengono RIMOSSI dal settore, non copiati. È la stessa
    // semantica di buildNode() — che compatta pts in place estraendo il proprio
    // sottocampione — ed è ciò che rende l'octree una PARTIZIONE dei punti:
    // "Each point belongs to EXACTLY ONE node", come dichiara ICloudSource.h.
    // Copiandoli, come faceva la versione precedente, i punti dello scheletro
    // finivano sia nei nodi intermedi sia nel sottoalbero del settore, e il
    // file conteneva 9·internalMax punti in più di quanti l'header ne
    // dichiarasse (misurato: 3'072'000 contro 3'000'000).
    std::vector<PointSet> sectSamples(SECT_COUNT);
    for (auto& s : sectSamples) s.stride = attrStride;
    std::vector<int>  sectNodeIdx(SECT_COUNT, -1);
    std::atomic<bool> ok{true};

    // Quanti settori popolati ha ciascun ottante di livello 0. Serve a dare a
    // ogni settore la quota ESATTA che il nodo intermedio gli chiederà, così
    // il campione può essere estratto già nella fase parallela: prelevarne di
    // più significherebbe doverne restituire l'eccesso al settore dopo che
    // buildNode l'ha già consumato. Ricavabile da sectCounts, noto dal pass 1.
    int octLive[8] = {0,0,0,0,0,0,0,0};
    for (int s = 0; s < SECT_COUNT; ++s)
        if (sectCounts[s] > 0) ++octLive[s / 8];

    // Quota del campione dell'ottante che spetta al settore: internalMax
    // spartito fra i settori popolati dello stesso ottante. Unica definizione
    // per il percorso in memoria e per quello su disco.
    auto sectorQuota = [&](int sect) -> int64_t {
        return std::max<int64_t>(1, params_.internalMax / std::max(1, octLive[sect / 8]));
    };
    auto sectorPath = [&](int sect) {
        return tmpDir.path() + QString("/%1.bin").arg(sect);
    };

    auto buildSector = [&](int sect) {
        if (!ok.load(std::memory_order_relaxed)) return;

        // Load sector file into RAM (peak ≈ sector_size × 2 in buildNode).
        // Qui arrivano solo settori che passano loadableCell(): gli altri sono
        // già stati costruiti da buildNodeFromSpill prima delle ondate.
        PointSet sectPts;
        if (!loadSpill(sectorPath(sect), attrStride, sectPts)) {
            ok.store(false, std::memory_order_relaxed);
            return;
        }
        if (sectPts.empty()) return;

        qInfo() << "  sector" << sect << ":" << sectPts.size() << "pts";

        // Campione del settore, uniforme (Algorithm S — vedi buildNode sopra
        // per il razionale: stride campiona regolarmente lungo la traiettoria
        // di scansione, casuale no). Va preso ORA, perché buildNode qui sotto
        // consuma sectPts. Seed da sectBmin/sectBmax[sect] (bbox del settore,
        // fissata dalla partizione spaziale) e non da "idx" (il nodo verrà
        // allocato pochi istanti dopo tramite lo stesso nodeCursor_ atomico
        // conteso da tutti i settori dell'onda corrente, quindi il suo valore
        // dipende dall'ordine di schedulazione) — la bbox invece è la stessa
        // ad ogni run, garantendo un campione riproducibile a parità di input.
        {
            auto& smp = sectSamples[static_cast<size_t>(sect)];
            const int64_t n = static_cast<int64_t>(sectPts.size());
            // Quota esatta che il nodo intermedio di questo ottante prenderà:
            // internalMax spartito fra i settori popolati dell'ottante. Se ne
            // preleva né più né meno, così quanto esce di qui è esattamente
            // quanto finisce nello scheletro e nulla va perso né duplicato.
            const int64_t k = std::min<int64_t>(sectorQuota(sect), n);
            smp.reserve(static_cast<size_t>(k));
            std::mt19937_64  rng = nodeSampleRng(sectBmin[sect], sectBmax[sect], SPLIT_DEPTH);
            SelectionSampler sampler{k, n, rng};
            // Estrazione con compattazione in place: i selezionati vanno in
            // smp, i superstiti scorrono in testa a sectPts. writePos <= i
            // sempre, quindi non si sovrascrive mai un punto non ancora letto.
            size_t writePos = 0;
            for (int64_t i = 0; i < n; ++i) {
                if (sampler.select()) smp.append(sectPts, static_cast<size_t>(i));
                else sectPts.moveWithin(writePos++, static_cast<size_t>(i));
            }
            sectPts.resize(writePos);
        }
        if (sectPts.empty()) {
            // Settore interamente assorbito dal campione dell'ottante (accade
            // solo su settori minuscoli). Nessun sotto-albero da costruire: i
            // suoi punti vivono ora nel nodo intermedio, che resta comunque
            // una copertura corretta di quest'area.
            return;
        }

        // Il settore diventa un vero sotto-octree: si alloca il suo nodo radice
        // e si richiama la STESSA buildNode() ricorsiva del caso non-streaming.
        // Da qui in poi il settore è trattato come una nuvola indipendente, con
        // la sua bbox e i suoi punti, senza sapere nulla degli altri 63.
        const int idx = newNode(SPLIT_DEPTH, sectBmin[sect], sectBmax[sect]);
        if (idx < 0) { ok.store(false, std::memory_order_relaxed); return; }
        sectNodeIdx[static_cast<size_t>(sect)] = idx;

        // NB: l'aggancio al nodo padre è deliberatamente rimandato alla fase
        // seriale — childMask è un uint8_t condiviso fra gli 8 settori dello
        // stesso ottante, e un |= concorrente sarebbe una corsa.
        if (!buildNode(sectPts, sectBmin[sect], sectBmax[sect], SPLIT_DEPTH, idx))
            ok.store(false, std::memory_order_relaxed);
    };

    // Settori troppo grandi per essere caricati: uno alla volta, perché
    // ciascuno sfora il budget già da solo e non può condividere un'ondata. I
    // loro pezzi che stanno in memoria usano buildNode con tutto il team.
    for (int sect : outOfCore) {
        const int64_t n = sectCounts[sect];
        qInfo() << "  sector" << sect << ":" << n << "pts, split on disk";
        const int idx = newNode(SPLIT_DEPTH, sectBmin[sect], sectBmax[sect]);
        if (idx < 0) { ok.store(false); break; }
        sectNodeIdx[static_cast<size_t>(sect)] = idx;
        if (!buildNodeFromSpill(sectorPath(sect), n, sectBmin[sect], sectBmax[sect],
                                SPLIT_DEPTH, idx, memBudget,
                                &sectSamples[static_cast<size_t>(sect)],
                                std::min<int64_t>(sectorQuota(sect), n))) {
            ok.store(false);
            break;
        }
    }

    for (const auto& wave : waves) {
        const int waveSize = static_cast<int>(wave.size());
#if defined(_OPENMP)
#pragma omp parallel num_threads(maxThreads)
        {
            // I thread che esauriscono presto il proprio settore restano alla
            // barriera implicita di "omp for", dove OpenMP permette loro di
            // eseguire i task generati dalla ricorsione degli altri settori:
            // lo sbilancio fra settori grandi e piccoli si riassorbe da solo.
#pragma omp for schedule(dynamic, 1)
            for (int k = 0; k < waveSize; ++k)
                buildSector(wave[static_cast<size_t>(k)]);
        }
#else
        for (int k = 0; k < waveSize; ++k)
            buildSector(wave[static_cast<size_t>(k)]);
#endif
        if (!ok.load(std::memory_order_relaxed)) break;
    }

    if (buildFailed_.load(std::memory_order_relaxed)) {
        closeOutput();
        if (error) *error = "Node count exceeded estimate during streaming build";
        return false;
    }
    if (!ok.load(std::memory_order_relaxed)) {
        closeOutput();
        if (error) *error = "buildNode failed for one or more sectors";
        return false;
    }

    // ── Assemble the 2-level skeleton (serial: ≤ 64 × internalMax points) ───
    // rootSample raccoglie un sottocampione di punti (max internalMax) da
    // mostrare quando la camera vede l'intera nuvola da lontano: senza questo
    // il nodo radice sarebbe vuoto finché non si scende fin dentro un settore.
    PointSet rootSample;
    rootSample.stride = attrStride;
    rootSample.reserve(params_.internalMax);

    for (int oct0 = 0; oct0 < 8; ++oct0) {
        const int parent = oct0NodeIdx[oct0];

        for (int oct1 = 0; oct1 < 8; ++oct1) {
            const int sect = oct0 * 8 + oct1;
            if (sectNodeIdx[static_cast<size_t>(sect)] < 0) continue;
            nodes_[parent].childIdx[oct1] = sectNodeIdx[static_cast<size_t>(sect)];
            nodes_[parent].childMask |= static_cast<uint8_t>(1 << oct1);
        }

        // Campione del nodo di livello 1: la CONCATENAZIONE dei campioni dei
        // suoi settori. Nella fase parallela ciascuno ha già estratto
        // esattamente la propria quota (internalMax/live), quindi qui non si
        // ricampiona più. La versione precedente ricampionava perché prelevava
        // internalMax interi per settore e doveva poi ridurli — ma quel
        // prelievo era una copia, e l'eccesso restava anche nel settore.
        // Prendere una quota PER SETTORE, invece di riempire in ordine fino a
        // internalMax, evita che i primi settori esauriscano il budget
        // lasciando gli ultimi del tutto assenti dal LOD di questo livello.
        PointSet oct0Sample;
        oct0Sample.stride = attrStride;
        oct0Sample.reserve(params_.internalMax);
        for (int oct1 = 0; oct1 < 8; ++oct1) {
            const int sect = oct0 * 8 + oct1;
            auto& smp = sectSamples[static_cast<size_t>(sect)];
            for (size_t i = 0; i < smp.size(); ++i)
                oct0Sample.append(smp, i);
            smp.release();
        }

        // Il test va fatto DOPO aver raccolto il campione, non prima: da quando
        // il campione è estratto per rimozione, un settore abbastanza piccolo
        // può essere assorbito per intero e non produrre alcun sotto-albero.
        // Un ottante fatto solo di settori simili ha childMask == 0 pur
        // possedendo punti, che uscendo qui andrebbero perduti.
        if (nodes_[parent].childMask == 0 && oct0Sample.empty())
            continue;   // ottante davvero vuoto

        // Quota della radice, estratta PRIMA di scrivere il nodo dell'ottante e
        // per rimozione: un punto promosso alla radice non deve restare anche
        // nell'ottante, o comparirebbe due volte nel file.
        {
            const int64_t quotaRoot = std::max<int64_t>(1, params_.internalMax / 8);
            const int64_t remaining = static_cast<int64_t>(params_.internalMax) - static_cast<int64_t>(rootSample.size());
            const int64_t take = std::min<int64_t>({quotaRoot, remaining,
                                                      static_cast<int64_t>(oct0Sample.size())});
            if (take > 0) {
                std::mt19937_64  rng = nodeSampleRng(oct0Bmin[oct0], oct0Bmax[oct0], 1);
                SelectionSampler sampler{take, static_cast<int64_t>(oct0Sample.size()), rng};
                size_t writePos = 0;
                for (int64_t i = 0; i < static_cast<int64_t>(oct0Sample.size()); ++i) {
                    if (sampler.select()) rootSample.append(oct0Sample, static_cast<size_t>(i));
                    else oct0Sample.moveWithin(writePos++, static_cast<size_t>(i));
                }
                oct0Sample.resize(writePos);
            }
        }

        // Write oct0 intermediate node sample: i nodi intermedi, a differenza
        // delle foglie, contengono solo un sottocampione rappresentativo.
        if (!writeNodePayload(parent, oct0Sample)) {
            closeOutput();
            if (error) *error = "I/O error writing octant sample";
            return false;
        }

        // Register oct0 node as child of root
        nodes_[rootIdx].childIdx[oct0] = parent;
        nodes_[rootIdx].childMask     |= static_cast<uint8_t>(1 << oct0);
    }

    // ── Write root node sample ────────────────────────────────────────────────
    // Ultimo pezzo di payload scritto: il campione della radice, raccolto
    // ottante per ottante nel ciclo sopra. Con questo il file .ooc contiene
    // ora TUTTI i punti (nei nodi foglia, scritti da buildNode) più i
    // campioni via via più grossolani nei nodi intermedi e nella radice.
    if (!writeNodePayload(rootIdx, rootSample)) {
        closeOutput();
        if (error) *error = "I/O error writing root sample";
        return false;
    }

    // ── Finalise: write the real header + index tables over the reserved region
    // All'inizio della funzione il blocco header+nodi era stato riservato come
    // byte azzerati (dataBase). Ora che l'albero è completo lo si sovrascrive
    // con l'header vero e le tabelle reali — i dati dei punti e degli attributi,
    // già scritti via via da buildNode/oct0Sample/rootSample, restano dove sono:
    // solo l'indice cambia. In coda vanno i blob dei metadati sorgente.
    // nodes_ era dimensionato al limite superiore: lo si taglia a quanti nodi
    // sono stati davvero usati prima di serializzarlo.
    const uint64_t realNodeCount = nodeCursor_.load(std::memory_order_relaxed);
    nodes_.resize(static_cast<size_t>(realNodeCount));
    if (attrStride_) attrNodes_.resize(static_cast<size_t>(realNodeCount));

    if (!finalizeOutput(outPath, error)) return false;

    qInfo() << "buildStreaming done: nodes=" << nodes_.size()
            << "written=" << attrRegionEnd_ / (1024*1024) << "MB";
    return true;
}

// ── OocCloud::load ───────────────────────────────────────────────────────────

bool OocCloud::load(const QString& path)
{
    // ── Release any previous mapping ─────────────────────────────────────────
    unmapFile();

    // ── Read header and node descriptors ─────────────────────────────────────
    std::ifstream f(path.toStdString(), std::ios::binary);
    if (!f) { qWarning() << "Cannot open" << path; return false; }

    // ── Header, sized by version ─────────────────────────────────────────────
    //   The node table begins immediately after the header, and v1/v2 headers
    //   differ in length, so the version has to be known before anything past
    //   the header can be located. Read the 8-byte magic+version prefix first,
    //   then the rest according to what it says.
    //   (Point payload offsets are absolute and stored per node, so they need
    //   no adjustment between versions.)
    struct { uint32_t magic; uint32_t version; } prefix{};
    f.read(reinterpret_cast<char*>(&prefix), sizeof(prefix));
    if (!f) { qWarning() << "Truncated header in" << path; return false; }
    if (prefix.magic != OOC_MAGIC) {
        qWarning() << "Bad magic in" << path;
        return false;
    }

    uint64_t nodeTableOffset = oocHeaderSizeForVersion(prefix.version);
    if (nodeTableOffset == 0) {
        // Refused rather than guessed at: a future layout may move the node
        // table, and reading it at the wrong offset yields plausible-looking
        // garbage instead of an error.
        qWarning() << path << "is OOC format version" << prefix.version
                   << "but this build only reads up to version" << OOC_VERSION
                   << "— rebuild the file or update the viewer.";
        return false;
    }

    hdr_ = OocHeader{};
    attrNodes_.clear();
    blobs_.clear();
    blobDir_.clear();
    blobCache_.clear();
    blobCached_.clear();
    origin_[0] = origin_[1] = origin_[2] = 0.0;

    if (prefix.version == 1) {
        // Legacy: no parameters on disk. They must be assumed to be the values
        // the v1 builder was hard-coded with — NOT the current defaults, which
        // would misdescribe the file.
        OocHeaderV1 v1{};
        f.seekg(0);
        f.read(reinterpret_cast<char*>(&v1), sizeof(v1));
        if (!f) { qWarning() << "Truncated v1 header in" << path; return false; }

        hdr_.magic       = v1.magic;
        hdr_.version     = v1.version;
        hdr_.totalPoints = v1.totalPoints;
        std::memcpy(hdr_.globalBmin, v1.globalBmin, 12);
        std::memcpy(hdr_.globalBmax, v1.globalBmax, 12);
        hdr_.nodeCount   = v1.nodeCount;

        params_ = OocBuildParams::v1Defaults();
        hdr_.internalMax = params_.internalMax;
        hdr_.leafMax     = params_.leafMax;
        hdr_.maxLevel    = params_.maxLevel;
    } else if (prefix.version == OOC_VERSION_V2) {
        // v2 knows the build parameters but nothing about origin, attributes or
        // source metadata: those header fields stay zero, and every v3 accessor
        // consequently reports "absent" rather than inventing a value.
        OocHeaderV2 v2{};
        f.seekg(0);
        f.read(reinterpret_cast<char*>(&v2), sizeof(v2));
        if (!f) { qWarning() << "Truncated v2 header in" << path; return false; }

        hdr_.magic       = v2.magic;
        hdr_.version     = v2.version;
        hdr_.totalPoints = v2.totalPoints;
        std::memcpy(hdr_.globalBmin, v2.globalBmin, 12);
        std::memcpy(hdr_.globalBmax, v2.globalBmax, 12);
        hdr_.nodeCount   = v2.nodeCount;
        hdr_.internalMax = v2.internalMax;
        hdr_.leafMax     = v2.leafMax;
        hdr_.maxLevel    = v2.maxLevel;

        params_.internalMax = hdr_.internalMax;
        params_.leafMax     = hdr_.leafMax;
        params_.maxLevel    = hdr_.maxLevel;
    } else {
        f.seekg(0);
        f.read(reinterpret_cast<char*>(&hdr_), sizeof(hdr_));
        if (!f) { qWarning() << "Truncated v3 header in" << path; return false; }

        params_.internalMax = hdr_.internalMax;
        params_.leafMax     = hdr_.leafMax;
        params_.maxLevel    = hdr_.maxLevel;

        origin_[0] = hdr_.originX;
        origin_[1] = hdr_.originY;
        origin_[2] = hdr_.originZ;
    }

    nodes_.resize(hdr_.nodeCount);
    f.seekg(static_cast<std::streamoff>(nodeTableOffset));
    f.read(reinterpret_cast<char*>(nodes_.data()),
           static_cast<std::streamsize>(hdr_.nodeCount * sizeof(NodeDesc)));
    if (!f) { qWarning() << "Truncated node table in" << path; return false; }

    // ── v3: attribute table and metadata blobs ───────────────────────────────
    //   Both are index-sized, not payload-sized: the attribute table is 16 B per
    //   node and the blobs are source headers measured in kilobytes, so loading
    //   them eagerly at open costs nothing measurable. The attribute PAYLOAD —
    //   which can be larger than the point payload — is never touched here.
    if (hdr_.attrTableOffset && hdr_.attrStride) {
        attrNodes_.resize(hdr_.nodeCount);
        f.seekg(static_cast<std::streamoff>(hdr_.attrTableOffset));
        f.read(reinterpret_cast<char*>(attrNodes_.data()),
               static_cast<std::streamsize>(hdr_.nodeCount * sizeof(NodeAttrDesc)));
        if (!f) {
            // A truncated attribute table is not fatal to viewing: the geometry
            // is intact and complete. Dropping the attributes and saying so
            // beats refusing to open a file the user can still work with.
            qWarning() << "Truncated attribute table in" << path
                       << "— attributes will not be available";
            attrNodes_.clear();
            f.clear();
        }
    }

    if (hdr_.blobDirOffset && hdr_.blobCount) {
        blobDir_.resize(hdr_.blobCount);
        f.seekg(static_cast<std::streamoff>(hdr_.blobDirOffset));
        f.read(reinterpret_cast<char*>(blobDir_.data()),
               static_cast<std::streamsize>(blobDir_.size() * sizeof(OocBlobEntry)));
        if (f) {
            blobCache_.assign(blobDir_.size(), QByteArray{});
            blobCached_.assign(blobDir_.size(), false);
        } else {
            qWarning() << "Unreadable blob directory in" << path;
            blobDir_.clear();
            f.clear();
        }
    }

    f.close();

        // At this point, nodes_ is a compact on-disk mirror in RAM:
        // each descriptor has child topology + bbox + point blob location.

    // ── Build parent-index map (O(N), ~150 KB for 38 k nodes) ───────────────
    // parentOf_[child] = parent enables constant-time upward traversal.
    parentOf_.assign(hdr_.nodeCount, -1);
    for (int i = 0; i < static_cast<int>(hdr_.nodeCount); ++i)
        for (int c = 0; c < 8; ++c)
            if (nodes_[i].childIdx[c] >= 0)
                parentOf_[nodes_[i].childIdx[c]] = i;

    path_ = path;

    // ── Memory-map the entire file ────────────────────────────────────────────
    // After this, loadNodeData() becomes a plain memcpy — no per-call syscalls.
    if (!mapFile(path))
        qWarning() << "mmap failed, falling back to per-call file I/O";

    qInfo() << "Loaded cloud:" << hdr_.totalPoints << "pts,"
            << hdr_.nodeCount << "nodes, v" << hdr_.version
            << "(internalMax=" << params_.internalMax
            << "leafMax=" << params_.leafMax
            << "maxLevel=" << params_.maxLevel
            << (hdr_.version == 1 ? "assumed" : "from header")
            << "), attrs=" << (hasAttributes() ? hdr_.attrStride : 0) << "B/pt,"
            << blobDir_.size() << "metadata blob(s), mmap="
            << (mappedFile_ ? "yes" : "no") << "from" << path;
    return true;
}

// ── OocCloud::loadNodeAttr / nodeAttrView ────────────────────────────────────
//   The archive-side twin of loadNodeData/nodeDataView. Kept off ICloudSource
//   deliberately: COPC and Potree have no equivalent stream, and an exporter
//   that wants attributes wants an OocCloud specifically.

bool OocCloud::loadNodeAttr(int nodeIdx, std::vector<uint8_t>& out) const
{
    out.clear();
    if (!hasAttributes()) return false;
    if (nodeIdx < 0 || nodeIdx >= static_cast<int>(attrNodes_.size())) return false;

    const NodeAttrDesc& ad = attrNodes_[static_cast<size_t>(nodeIdx)];
    // The pair is checked rather than assumed: a node whose attribute count has
    // drifted from its point count would hand the caller attributes belonging to
    // different points, which is worse than no attributes at all.
    if (ad.attrCount != nodes_[static_cast<size_t>(nodeIdx)].pointCount) {
        qWarning() << "Node" << nodeIdx << "has" << ad.attrCount
                   << "attribute records for" << nodes_[static_cast<size_t>(nodeIdx)].pointCount
                   << "points — attributes withheld";
        return false;
    }
    if (ad.attrCount == 0) return true;

    const size_t bytes = static_cast<size_t>(ad.attrCount) * hdr_.attrStride;
    out.resize(bytes);

    if (mappedFile_) {
        if (ad.attrOffset + bytes > mappedSize_) { out.clear(); return false; }
        std::memcpy(out.data(), static_cast<const char*>(mappedFile_) + ad.attrOffset, bytes);
        return true;
    }

    std::ifstream f(path_.toStdString(), std::ios::binary);
    if (!f) { out.clear(); return false; }
    f.seekg(static_cast<std::streamoff>(ad.attrOffset));
    f.read(reinterpret_cast<char*>(out.data()), static_cast<std::streamsize>(bytes));
    if (!f) { out.clear(); return false; }
    return true;
}

const uint8_t* OocCloud::nodeAttrView(int nodeIdx) const
{
    if (!mappedFile_ || !hasAttributes()) return nullptr;
    if (nodeIdx < 0 || nodeIdx >= static_cast<int>(attrNodes_.size())) return nullptr;

    const NodeAttrDesc& ad = attrNodes_[static_cast<size_t>(nodeIdx)];
    if (ad.attrCount != nodes_[static_cast<size_t>(nodeIdx)].pointCount) return nullptr;
    if (ad.attrOffset + static_cast<uint64_t>(ad.attrCount) * hdr_.attrStride > mappedSize_)
        return nullptr;

    return reinterpret_cast<const uint8_t*>(
        static_cast<const char*>(mappedFile_) + ad.attrOffset);
}

// ── OocCloud::blob / crsWkt ──────────────────────────────────────────────────

QByteArray OocCloud::blob(uint32_t tag, int flags) const
{
    // During a build the payloads are still in blobs_ and there is no file to
    // read them back from.
    for (const auto& b : blobs_)
        if (b.tag == tag && (flags < 0 || b.flags == static_cast<uint32_t>(flags)))
            return b.data;

    for (size_t i = 0; i < blobDir_.size(); ++i) {
        const OocBlobEntry& e = blobDir_[i];
        if (e.tag != tag) continue;
        if (flags >= 0 && e.flags != static_cast<uint32_t>(flags)) continue;

        if (blobCached_[i]) return blobCache_[i];
        blobCached_[i] = true;   // set first: a failed read caches the emptiness
                                 // rather than retrying on every call

        // 2 GiB is far past any legitimate metadata blob; a larger one means a
        // corrupt directory, and allocating on its word would be the crash.
        if (e.size == 0 || e.size > (1ull << 31)) return {};

        if (mappedFile_ && e.offset + e.size <= mappedSize_) {
            blobCache_[i] = QByteArray(
                static_cast<const char*>(mappedFile_) + e.offset,
                static_cast<qsizetype>(e.size));
            return blobCache_[i];
        }

        std::ifstream f(path_.toStdString(), std::ios::binary);
        if (!f) return {};
        QByteArray data(static_cast<qsizetype>(e.size), Qt::Uninitialized);
        f.seekg(static_cast<std::streamoff>(e.offset));
        f.read(data.data(), static_cast<std::streamsize>(e.size));
        if (!f) return {};
        blobCache_[i] = std::move(data);
        return blobCache_[i];
    }
    return {};
}

QString OocCloud::crsWkt() const
{
    return QString::fromUtf8(blob(OocBlobTag::Wkt));
}

// ── OocCloud::loadNodeData ───────────────────────────────────────────────────
// Thread-safe.
// Fast path (mmap available): plain memcpy, zero syscalls.
// Fallback: opens its own file descriptor per call.

bool OocCloud::loadNodeData(int nodeIdx, std::vector<Point3f>& out) const
{
    // NodeDesc stores where a node's point blob lives in the .ooc file.
    // nodeIdx is therefore both a topology handle and an I/O descriptor key.
    const NodeDesc& nd = nodes_[nodeIdx];
    out.resize(nd.pointCount);
    if (nd.pointCount == 0) return true;

    const size_t bytes = nd.pointCount * sizeof(Point3f);

    // Metrics: the OOC1 payload is already in the runtime point layout, so the
    // bytes read off storage and the bytes delivered are the same number and
    // there is no decode stage at all. That identity is the baseline the COPC
    // backend is measured against.
    const auto t0 = std::chrono::steady_clock::now();
    bool ok = true;

    if (mappedFile_) {
        // Fast path: copy directly from mapped bytes (no seek/read syscall).
        std::memcpy(out.data(),
                    static_cast<const char*>(mappedFile_) + nd.dataOffset,
                    bytes);
    } else {
        // Fallback: per-call file I/O
        std::ifstream f(path_.toStdString(), std::ios::binary);
        if (!f) return false;
        f.seekg(static_cast<std::streamoff>(nd.dataOffset));
        f.read(reinterpret_cast<char*>(out.data()),
               static_cast<std::streamsize>(bytes));
        ok = f.good();
    }

    const auto dt = std::chrono::duration_cast<std::chrono::nanoseconds>(
                        std::chrono::steady_clock::now() - t0).count();

    auto& m = metrics_;
    m.nodeLoads.fetch_add(1, std::memory_order_relaxed);
    m.ioNanos.fetch_add(static_cast<uint64_t>(dt), std::memory_order_relaxed);
    if (ok) {
        m.pointsDelivered.fetch_add(nd.pointCount, std::memory_order_relaxed);
        m.storageBytesRead.fetch_add(bytes, std::memory_order_relaxed);
        m.pointBytesDelivered.fetch_add(bytes, std::memory_order_relaxed);
    }
    return ok;
}

// ── OocCloud::storageBytes / formatDetails ───────────────────────────────────

uint64_t OocCloud::storageBytes() const
{
    if (mappedSize_) return mappedSize_;
    QFileInfo fi(path_);
    return fi.exists() ? static_cast<uint64_t>(fi.size()) : 0;
}

QString OocCloud::formatDetails() const
{
    // The build parameters are shown because they are a property of THIS file,
    // not of the running build — two .ooc files opened side by side can legally
    // report different ones. For a v1 file they are the historical values the
    // v1 builder used, flagged as assumed since the file does not record them.
    QString attrs = "none (geometry only)";
    if (hasAttributes()) {
        switch (attrSchema()) {
            case OocAttrSchema::RawLas:
                attrs = QString("raw LAS fmt %1, %2 B/pt")
                            .arg(hdr_.sourcePointFormat).arg(hdr_.attrStride);
                break;
            case OocAttrSchema::CanonicalE57: {
                QStringList fields;
                for (uint32_t b = 0; b < E57F_Count; ++b)
                    if (hdr_.canonFieldMask & (1u << b)) fields << oocE57FieldName(b);
                attrs = QString("E57 canonical [%1], %2 B/pt")
                            .arg(fields.join(' ')).arg(hdr_.attrStride);
                break;
            }
            default:
                attrs = QString("%1 B/pt").arg(hdr_.attrStride);
                break;
        }
        if (hasSourceIndex()) attrs += " + source order";
    }

    return QString("OOC1 v%1 · %2 nodes · uncompressed Point3f (16 B/pt) · "
                   "internal %3 / leaf %4 / depth cap %5%6 · attrs: %7 · "
                   "%8 metadata blob(s) · mmap %9")
        .arg(hdr_.version)
        .arg(nodes_.size())
        .arg(params_.internalMax)
        .arg(params_.leafMax)
        .arg(params_.maxLevel)
        .arg(hdr_.version == 1 ? " (assumed: v1 predates recording them)" : "")
        .arg(attrs)
        .arg(blobDir_.size())
        .arg(mappedFile_ ? "yes" : "no");
}

// ── OocCloud::nodeDataView ───────────────────────────────────────────────────
// Returns a direct pointer into the mmap'd file — zero-copy access.
// The caller must not write through this pointer or retain it past the next load().

const Point3f* OocCloud::nodeDataView(int nodeIdx) const
{
    if (!mappedFile_) return nullptr;

    // Counted separately from loadNodeData: a view costs nothing but the page
    // faults the caller triggers while reading, so it is neither I/O time nor
    // decode time. The ratio viewHits : nodeLoads is precisely the share of
    // accesses a compressed backend cannot serve this cheaply.
    metrics_.viewHits.fetch_add(1, std::memory_order_relaxed);
    metrics_.pointsDelivered.fetch_add(nodes_[nodeIdx].pointCount,
                                       std::memory_order_relaxed);

    // Zero-copy pointer into mapped bytes; caller reads directly from file-backed
    // memory. This is ideal for transient visualization queries.
    return reinterpret_cast<const Point3f*>(
        static_cast<const char*>(mappedFile_) + nodes_[nodeIdx].dataOffset);
}
