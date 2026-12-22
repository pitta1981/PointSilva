#include "OocCloud.h"
#include "CloudReader.h"      // reclaimableSystemMemoryBytes() — sizes the pass-2 waves
#include "FileMapping.h"      // FileMapping::willNeed() — node read-ahead
#include "BuildMetrics.h"      // per-phase timing/memory, only when setMetrics() was called
#include "SpillWriter.h"       // pass-1 / split sector files, written from a background thread
#include <QDebug>
#include <QTemporaryDir>
#include <QFileInfo>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <future>
#include <limits>
#include <memory>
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
#include <sys/resource.h>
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
    if (readFd_ >= 0) { ::close(readFd_); readFd_ = -1; }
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
    if (m == MAP_FAILED) { ::close(fd); return false; }

    mappedFile_ = m;
    mappedSize_ = size;
    // How cold node payloads reach memory. Default on macOS: page faults on
    // the mapping (zero-copy kept), with each node's read-ahead requested from
    // the file system (F_RDADVISE) rather than from the VM (MADV_WILLNEED).
    // On APFS the VM hint barely helps: a cold 2e7-point traversal of a 77M-
    // point cloud ran at 65-100 Mpts/s with MADV_WILLNEED and 170-175 with
    // F_RDADVISE, close to the SSD's sequential rate; the cold first frame
    // went from 16-53 ms to 9-10 ms. OOC_READ_MODE=mmap|rdadvise|pread
    // overrides it for A/B runs (pread: explicit read per node, no zero-copy;
    // as fast cold, ~40% slower warm because of the copy).
#if defined(__APPLE__)
    readMode_   = ReadMode::RdAdvise;
#else
    readMode_   = ReadMode::Mmap;
#endif
    if (const char* rm = std::getenv("OOC_READ_MODE")) {
        if      (std::strcmp(rm, "mmap") == 0)     readMode_ = ReadMode::Mmap;
        else if (std::strcmp(rm, "rdadvise") == 0) readMode_ = ReadMode::RdAdvise;
        else if (std::strcmp(rm, "pread") == 0)    readMode_ = ReadMode::Pread;
    }
    if (readMode_ == ReadMode::Mmap) ::close(fd);
    else                             readFd_ = fd;   // kept for F_RDADVISE / pread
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
    const uint64_t len = static_cast<uint64_t>(nd.pointCount) * sizeof(Point3f);
#if defined(__APPLE__)
    if (readFd_ >= 0) {
        if (len == 0) return;
        // Skip the fcntl when the node is already resident (it costs ~5% of
        // warm throughput). The probe is a page strictly INSIDE the node: its
        // first and last pages are shared with the neighbouring nodes in the
        // file and are often resident while the node itself is cold — testing
        // those skipped cold nodes and lost the whole gain.
        static const bool probe = !std::getenv("OOC_RDA_NO_PROBE");
        if (probe) {
            static const uint64_t page = static_cast<uint64_t>(sysconf(_SC_PAGESIZE));
            const uint64_t firstFull = (nd.dataOffset + page - 1) & ~(page - 1);
            const uint64_t endFull   = (nd.dataOffset + len) & ~(page - 1);
            if (endFull > firstFull) {
                const uint64_t mid = firstFull + ((endFull - firstFull) / page / 2) * page;
                char v = 0;
                if (::mincore(static_cast<char*>(mappedFile_) + mid, 1, &v) == 0
                    && (v & MINCORE_INCORE))
                    return;
            }
        }
        radvisory ra{};
        ra.ra_offset = static_cast<off_t>(nd.dataOffset);
        ra.ra_count  = static_cast<int>(len);
        ::fcntl(readFd_, F_RDADVISE, &ra);
        return;
    }
#endif
    FileMapping::willNeed(mappedFile_, mappedSize_, nd.dataOffset, len);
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

bool OocCloud::writeNodePayload(int selfIdx, const Point3f* xyz, const uint8_t* attr, size_t count)
{
    const uint64_t n       = static_cast<uint64_t>(count);
    const uint64_t ptBytes = n * sizeof(Point3f);
    const uint64_t ptOff   = buildWriteOffset_.fetch_add(ptBytes, std::memory_order_relaxed);

    nodes_[selfIdx].dataOffset = ptOff;
    nodes_[selfIdx].pointCount = static_cast<uint32_t>(n);

    bool ok = writeAt(ptOff, xyz, static_cast<size_t>(ptBytes));

    if (ok && attrStride_) {
        const uint64_t aBytes = n * attrStride_;
        const uint64_t aOff   = attrWriteOffset_.fetch_add(aBytes, std::memory_order_relaxed);
        attrNodes_[selfIdx].attrOffset = aOff;
        attrNodes_[selfIdx].attrCount  = static_cast<uint32_t>(n);
        ok = writeAt(aOff, attr, static_cast<size_t>(aBytes));
    }
    return ok;
}

bool OocCloud::writeNodePayload(int selfIdx, PointSet& data)
{
    const bool ok = writeNodePayload(selfIdx, data.xyz.data(),
                                     data.stride ? data.attr.data() : nullptr, data.size());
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

// `salt` separates two draws taken from the same cell — the octant quota a
// sector gives up and the sector root's own sample. Seeded identically, the
// two would pick nearly the same positions in file order (scan order, hence
// nearly the same places in space) instead of independent ones.
static std::mt19937_64 nodeSampleRng(const float bmin[3], const float bmax[3], int level,
                                     uint32_t salt = 0)
{
    uint32_t words[8];
    std::memcpy(words,     bmin, 12);
    std::memcpy(words + 3, bmax, 12);
    words[6] = static_cast<uint32_t>(level);
    words[7] = salt;

    uint64_t seed = 0x9E3779B97F4A7C15ULL;
    for (uint32_t w : words)
        seed = mixBits64(seed ^ w);
    return std::mt19937_64(seed);
}
static constexpr uint32_t kSaltOctantQuota = 1;

// ── drawSortedSample ─────────────────────────────────────────────────────────
//   `k` distinct indices drawn uniformly from [0, n), returned ascending.
//
//   Costs O(k log k) random draws and sorting, independent of n. The selection
//   sampling it replaces (Knuth's Algorithm S) drew one random number per
//   point of the node, at every level of the tree: on a 1e8-point build that
//   was the single largest CPU cost of the whole conversion.
//
//   Method: draw the missing count iid, sort, drop duplicates, repeat until k
//   distinct values are held. Each round draws only as many as are missing,
//   so the k-th distinct value is always the last draw: the result is the set
//   of distinct values of an iid sequence stopped when it first holds k of
//   them, which by symmetry is uniform over all C(n, k) subsets. Above n/2 the
//   complement is drawn instead, so the rounds stay few.
static void drawSortedSample(int64_t k, int64_t n, std::mt19937_64& rng,
                             std::vector<int64_t>& out)
{
    out.clear();
    if (k <= 0 || n <= 0) return;
    if (k >= n) {
        out.resize(static_cast<size_t>(n));
        std::iota(out.begin(), out.end(), int64_t{0});
        return;
    }
    const bool    complement = k > n / 2;
    const int64_t m          = complement ? n - k : k;

    std::uniform_int_distribution<int64_t> d(0, n - 1);
    std::vector<int64_t> pick;
    pick.reserve(static_cast<size_t>(m));
    while (static_cast<int64_t>(pick.size()) < m) {
        for (int64_t missing = m - static_cast<int64_t>(pick.size()); missing > 0; --missing)
            pick.push_back(d(rng));
        std::sort(pick.begin(), pick.end());
        pick.erase(std::unique(pick.begin(), pick.end()), pick.end());
    }
    if (!complement) { out.swap(pick); return; }

    out.reserve(static_cast<size_t>(k));
    size_t j = 0;
    for (int64_t i = 0; i < n; ++i) {
        if (j < pick.size() && pick[j] == i) { ++j; continue; }
        out.push_back(i);
    }
}

// ── Build-time point buffers ─────────────────────────────────────────────────
//   PtsView addresses points and their attribute records by index without
//   owning them, so the recursion can run over a PointSet or a RawPts alike.
//   RawPts is an owning pair of arrays that is NOT zero-filled on allocation:
//   every slot is written before it is read, and a vector's resize() would
//   spend a full extra pass over a sector's memory setting it to zero first.
struct PtsView {
    Point3f* xyz    = nullptr;
    uint8_t* attr   = nullptr;
    uint32_t stride = 0;
    uint8_t* attrAt(size_t i) const { return attr + i * stride; }
};

struct RawPts {
    std::unique_ptr<Point3f[]> xyz;
    std::unique_ptr<uint8_t[]> attr;
    size_t   n      = 0;
    uint32_t stride = 0;

    void allocate(size_t count, uint32_t s) {
        xyz.reset(new Point3f[count]);                 // default-init: no zero fill
        attr.reset(s ? new uint8_t[count * s] : nullptr);
        n = count;
        stride = s;
    }
    void release() { xyz.reset(); attr.reset(); n = 0; }
    PtsView view() const { return {xyz.get(), attr.get(), stride}; }
};

// Hands the whole pages inside [p, p+bytes) back to the OS. Called on a
// leaf's slice of both ping-pong buffers once the leaf is on disk: nothing
// reads that range again, and returning it keeps a subtree's memory shrinking
// as it completes — as the per-level buffers of the old recursion did when
// they were freed — instead of holding 2× M until the last leaf. Pages shared
// with a neighbouring slice are left alone; the contents of released pages
// are simply forgotten.
static void releasePages(void* p, size_t bytes)
{
#if defined(__APPLE__) || defined(__linux__)
    static const uintptr_t page = static_cast<uintptr_t>(::sysconf(_SC_PAGESIZE));
    const uintptr_t lo = (reinterpret_cast<uintptr_t>(p) + page - 1) & ~(page - 1);
    const uintptr_t hi = (reinterpret_cast<uintptr_t>(p) + bytes) & ~(page - 1);
    if (p && hi > lo) {
#if defined(__APPLE__)
        ::madvise(reinterpret_cast<void*>(lo), hi - lo, MADV_FREE_REUSABLE);
#else
        ::madvise(reinterpret_cast<void*>(lo), hi - lo, MADV_DONTNEED);
#endif
    }
#else
    (void)p; (void)bytes;
#endif
}

static void releaseRange(const PtsView& v, size_t begin, size_t count)
{
    if (!v.xyz) return;
    releasePages(v.xyz + begin, count * sizeof(Point3f));
    if (v.stride && v.attr) releasePages(v.attrAt(begin), count * v.stride);
}

static PtsView viewOf(PointSet& p)
{
    return {p.xyz.data(), p.stride ? p.attr.data() : nullptr, p.stride};
}

// Moves the points at `idx` (ascending, relative to v[0]) out of the first `n`
// of `v` into `taken`, in index order, and closes the gaps by moving whole
// runs, so the survivors keep their order. Returns the survivor count.
static size_t extractSorted(const PtsView& v, size_t n, const std::vector<int64_t>& idx,
                            PointSet& taken)
{
    const uint32_t s = v.stride;
    taken.reserve(taken.size() + idx.size());
    size_t w = 0, r = 0;
    auto moveRun = [&](size_t end) {
        const size_t run = end - r;
        if (run && w != r) {
            std::memmove(v.xyz + w, v.xyz + r, run * sizeof(Point3f));
            if (s) std::memmove(v.attrAt(w), v.attrAt(r), run * s);
        }
        w += run;
    };
    for (int64_t i64 : idx) {
        const size_t i = static_cast<size_t>(i64);
        moveRun(i);
        taken.xyz.push_back(v.xyz[i]);
        if (s) taken.attr.insert(taken.attr.end(), v.attrAt(i), v.attrAt(i) + s);
        r = i + 1;
    }
    moveRun(n);
    return w;
}

// Runs fn(0..nb-1). Inside a parallel region the blocks become tasks, so the
// threads of the team that are idle — waiting at a barrier, or done with their
// own sector — take part in one large node's partition instead of watching a
// single thread do it. The result never depends on which thread ran a block.
template <class F>
static void runBlocks(size_t nb, F&& fn)
{
#if defined(_OPENMP) && _OPENMP >= 201511  // taskloop requires OpenMP 4.5
    if (nb > 1 && omp_in_parallel()) {
        auto* f = &fn;
#pragma omp taskloop grainsize(1) firstprivate(f)
        for (int64_t b = 0; b < static_cast<int64_t>(nb); ++b)
            (*f)(static_cast<size_t>(b));
        return;
    }
#endif
    for (size_t b = 0; b < nb; ++b) fn(b);
}

// ── OocCloud::buildNode ──────────────────────────────────────────────────────
//   Recursive DFS octree builder.
//
//   Memory strategy (a node processing M points determines peak RAM):
//   1. The subtree runs in TWO arrays of M points, allocated once at its root
//      and alternated level by level (ping-pong): a node reads its points from
//      one array and partitions the survivors into the same index range of the
//      other, where its children find them as contiguous slices. Peak 2× M —
//      the same as the counting sort it replaces, which also held pts and
//      "sorted" together at the root — but nothing is allocated, zero-filled
//      or copied per level any more: before, every level allocated a "sorted"
//      buffer AND copied each child slice into a vector of its own, so each
//      point crossed memory twice more per level than it does now.
//   2. The internal-node subsample is gathered into a small k-point buffer and
//      written at once; its points are simply skipped by the partition.
//   3. Node point data is written to the output immediately (writeNodePayload),
//      so the payload never accumulates across nodes.

bool OocCloud::buildNode(PointSet& pts,
                         const float bmin[3], const float bmax[3],
                         int level, int selfIdx)
{
    const size_t n = pts.size();
    const bool leaf = (n <= params_.leafMax || level >= static_cast<int>(params_.maxLevel));
    RawPts scratch;
    // Only the survivors are partitioned, so the second array needs n − k.
    if (!leaf) scratch.allocate(n - std::min<size_t>(params_.internalMax, n), pts.stride);
    const bool ok = buildTree(viewOf(pts), scratch.view(), n, bmin, bmax, level, selfIdx);
    pts.release();
    return ok;
}

bool OocCloud::buildNode(RawPts& pts,
                         const float bmin[3], const float bmax[3],
                         int level, int selfIdx)
{
    const size_t n = pts.n;
    const bool leaf = (n <= params_.leafMax || level >= static_cast<int>(params_.maxLevel));
    RawPts scratch;
    if (!leaf) scratch.allocate(n - std::min<size_t>(params_.internalMax, n), pts.stride);
    const bool ok = buildTree(pts.view(), scratch.view(), n, bmin, bmax, level, selfIdx);
    pts.release();
    return ok;
}

bool OocCloud::buildTree(const PtsView& pts, const PtsView& scratch, size_t count,
                         const float bmin[3], const float bmax[3],
                         int level, int selfIdx)
{
#if defined(_OPENMP)
    // Radice di una build in memoria (o figlio caricabile di un settore diviso
    // su disco): il team va creato qui, così sia i task dei sotto-alberi sia i
    // blocchi della partizione hanno thread su cui girare. Dentro le ondate di
    // buildStreaming il team esiste già e ci si limita a generare task.
    if (!omp_in_parallel()) {
        bool ok = false;
#pragma omp parallel num_threads(builderThreadCount())
        {
#pragma omp single
            ok = buildRange(pts, scratch, 0, count, bmin, bmax, level, selfIdx);
        }
        return ok;
    }
#endif
    return buildRange(pts, scratch, 0, count, bmin, bmax, level, selfIdx);
}

bool OocCloud::buildRange(const PtsView& src, const PtsView& dst,
                          size_t begin, size_t count,
                          const float bmin[3], const float bmax[3],
                          int level, int selfIdx)
{
    // Each invocation owns a spatial cell (bmin/bmax) and the points assigned
    // to it, src[begin, begin+count). It materializes exactly one octree node
    // and then optionally recurses into children.
    //
    // Invariants:
    // - src[begin, begin+count) holds exactly this node's points;
    // - dst[begin, begin+count) is free: nothing else reads or writes it, so
    //   the partition may scatter into it and sibling subtrees never collide;
    // - selfIdx already exists in nodes_ and is the destination descriptor;
    // - the node's payload is written to disk immediately, not retained.
    //
    // Come funziona in breve: la funzione riceve TUTTI i punti già assegnati
    // a una cella di spazio (bmin/bmax) e decide se questa cella è una foglia
    // (scrive tutti i punti e basta) oppure un nodo interno (tiene un
    // sottocampione, smista il resto negli 8 sotto-ottanti e richiama se
    // stessa ricorsivamente su ciascuno, level+1, a buffer scambiati).
    std::memcpy(nodes_[selfIdx].bmin, bmin, 12);
    std::memcpy(nodes_[selfIdx].bmax, bmax, 12);
    nodes_[selfIdx].level = level;

    const uint32_t stride = src.stride;

    // Foglia se i punti stanno sotto la soglia leafMax oppure se si è già
    // arrivati alla profondità massima maxLevel (cap di sicurezza, evita
    // ricorsione infinita nel caso patologico di punti quasi coincidenti che
    // non si separerebbero mai per bisezione dello spazio).
    // params_ è scritto una sola volta prima che parta qualunque thread di
    // build e da lì in poi è di sola lettura: nessuna sincronizzazione serve.
    const bool isLeaf = (count <= static_cast<size_t>(params_.leafMax) ||
                         level >= static_cast<int>(params_.maxLevel));
    if (isLeaf) {
        // Leaf policy: store every point assigned to this cell as-is, straight
        // out of the buffer it already sits in.
        const bool ok = writeNodePayload(selfIdx, src.xyz + begin,
                                         stride ? src.attrAt(begin) : nullptr, count);
        releaseRange(src, begin, count);
        releaseRange(dst, begin, count);
        return ok;
    }

    // ── Subsample (uniform random selection) ─────────────────────────────────
    // Nodo interno: NON tiene tutti i punti, solo un sottocampione fino a
    // internalMax (es. per il LOD "da lontano" — vedi LodManager).
    // Il campione è casuale uniforme e non a stride fisso: i file LiDAR sono
    // ordinati spazialmente (ordine di scansione/traiettoria), quindi "1 punto
    // ogni stride" nell'ordine dell'array campionerebbe regolarmente lungo la
    // traiettoria — artefatti a griglia/moiré nei LOD grossolani.
    // Il seed dipende solo da bmin/bmax/level (identità spaziale della cella,
    // NON selfIdx — vedi nodeSampleRng): lo stesso input produce sempre lo
    // stesso campione, indipendentemente da thread count/scheduling.
    const size_t k = std::min<size_t>(params_.internalMax, count);
    std::vector<int64_t> sel;   // indici relativi a begin, crescenti
    {
        std::mt19937_64 rng = nodeSampleRng(bmin, bmax, level);
        drawSortedSample(static_cast<int64_t>(k), static_cast<int64_t>(count), rng, sel);
    }
    {
        // Il campione del nodo va su disco SUBITO (non aspetta i figli): è ciò
        // che permette a loadNodeData() di mostrare questo livello dell'octree
        // indipendentemente da quanto dei figli è caricato.
        PointSet myPts;
        myPts.stride = stride;
        myPts.reserve(k);
        for (int64_t r : sel) {
            const size_t i = begin + static_cast<size_t>(r);
            myPts.xyz.push_back(src.xyz[i]);
            if (stride) myPts.attr.insert(myPts.attr.end(), src.attrAt(i), src.attrAt(i) + stride);
        }
        if (!writeNodePayload(selfIdx, myPts)) return false;
    }

    // ── Partition the survivors by octant: counting sort, src → dst ──────────
    // Stessa idea di binning geometrico vista in buildStreaming (centro della
    // cella corrente -> 3 confronti -> chiave a 3 bit 0..7). I punti del
    // campione vengono saltati, così compattazione e smistamento sono una
    // passata sola.
    const float cx = (bmin[0] + bmax[0]) * 0.5f;
    const float cy = (bmin[1] + bmax[1]) * 0.5f;
    const float cz = (bmin[2] + bmax[2]) * 0.5f;
    auto octKey = [cx, cy, cz](const Point3f& p) -> int {
        return ((p.x >= cx) ? 1 : 0)
             | ((p.y >= cy) ? 2 : 0)
             | ((p.z >= cz) ? 4 : 0);
    };

    // The node is cut into fixed blocks of its own index range. Blocks are
    // counted, then scattered, each into a private interval of every octant
    // (block b's points follow block b-1's). The output is therefore the
    // stable partition a serial loop would produce, whatever ran each block,
    // and no atomics are needed. Every count and offset is 64-bit: one node
    // can hold billions of points.
    constexpr size_t PART_BLOCK = size_t{1} << 16;
    const size_t nb = (count + PART_BLOCK - 1) / PART_BLOCK;
    std::vector<std::array<int64_t, 8>> blk(nb);

    // fn(i) for every i in [lo, hi) that is not in the sample.
    auto forSurvivors = [&sel](size_t lo, size_t hi, auto&& fn) {
        auto it = std::lower_bound(sel.begin(), sel.end(), static_cast<int64_t>(lo));
        size_t i = lo;
        while (i < hi) {
            const size_t stop = (it != sel.end() && static_cast<size_t>(*it) < hi)
                                ? static_cast<size_t>(*it) : hi;
            for (; i < stop; ++i) fn(i);
            if (stop < hi) { ++i; ++it; }   // salta il punto campionato
        }
    };

    runBlocks(nb, [&](size_t b) {
        std::array<int64_t, 8> c{};
        const size_t lo = b * PART_BLOCK, hi = std::min(count, lo + PART_BLOCK);
        forSurvivors(lo, hi, [&](size_t i) { ++c[octKey(src.xyz[begin + i])]; });
        blk[b] = c;
    });

    // Prefix sums: counts[i] totals, offsets[i] first index of octant i (relative
    // to begin), and blk[b][i] rewritten to block b's first slot in octant i.
    int64_t counts[8] = {};
    for (const auto& c : blk)
        for (int i = 0; i < 8; ++i) counts[i] += c[i];
    int64_t offsets[8];
    offsets[0] = 0;
    for (int i = 1; i < 8; ++i) offsets[i] = offsets[i-1] + counts[i-1];
    {
        int64_t acc[8];
        std::copy(offsets, offsets + 8, acc);
        for (auto& c : blk)
            for (int i = 0; i < 8; ++i) { const int64_t n = c[i]; c[i] = acc[i]; acc[i] += n; }
    }

    runBlocks(nb, [&](size_t b) {
        std::array<int64_t, 8> pos = blk[b];
        const size_t lo = b * PART_BLOCK, hi = std::min(count, lo + PART_BLOCK);
        forSurvivors(lo, hi, [&](size_t i) {
            const size_t s = begin + i;
            const size_t d = begin + static_cast<size_t>(pos[octKey(src.xyz[s])]++);
            dst.xyz[d] = src.xyz[s];
            if (stride) std::memcpy(dst.attrAt(d), src.attrAt(s), stride);
        });
    });
    blk.clear();
    blk.shrink_to_fit();
    sel.clear();
    sel.shrink_to_fit();

    // ── Recurse into non-empty octants ───────────────────────────────────────
    // Ogni figlio è una fetta contigua di dst; il suo buffer di smistamento è
    // la stessa fetta di src, che a questo punto è stata interamente letta.
    struct ChildWork {
        int    idx = -1;
        float  bmin[3], bmax[3];
        size_t begin = 0, count = 0;
    };
    ChildWork children[8];
    int nChildren = 0;

    for (int i = 0; i < 8; ++i) {
        if (counts[i] == 0) continue;   // ottante vuoto: nessun figlio da creare
        ChildWork& child = children[nChildren++];
        child.bmin[0] = (i & 1) ? cx : bmin[0];  child.bmax[0] = (i & 1) ? bmax[0] : cx;
        child.bmin[1] = (i & 2) ? cy : bmin[1];  child.bmax[1] = (i & 2) ? bmax[1] : cy;
        child.bmin[2] = (i & 4) ? cz : bmin[2];  child.bmax[2] = (i & 4) ? bmax[2] : cz;
        child.begin = begin + static_cast<size_t>(offsets[i]);
        child.count = static_cast<size_t>(counts[i]);

        // Indice del figlio allocato prima della ricorsione, così il padre ha
        // subito la sua tabella dei figli completa (childIdx/childMask), anche
        // se i figli girano in parallelo. Un solo fetch_add su nodeCursor_.
        child.idx = newNode(level + 1, child.bmin, child.bmax);
        if (child.idx < 0) return false;   // superato il bound sui nodi
        nodes_[selfIdx].childIdx[i] = child.idx;
        nodes_[selfIdx].childMask  |= static_cast<uint8_t>(1 << i);
    }

    const int childLevel = level + 1;
#if defined(_OPENMP)
    // Ogni figlio è un sotto-albero autonomo (fetta propria in entrambi i
    // buffer, bbox propria, nodi propri): l'unico stato condiviso sono i due
    // bump-allocator atomici (nodeCursor_, buildWriteOffset_). Lo si emette
    // quindi come task OpenMP a qualsiasi livello; il work-stealing bilancia
    // rami di dimensioni molto diverse, che è il caso di una nuvola reale.
    if (nChildren > 1) {
        std::atomic<bool> ok{true};

        // Parameters are ordinary variables in OpenMP clauses, including on
        // MSVC, where captured variables are treated as closure members.
        auto spawnChildren = [&](int taskLevel, std::atomic<bool>* taskOk) {
            for (int c = 0; c < nChildren; ++c) {
                ChildWork* cw = &children[c];
                // Sotto leafMax il figlio sarà una foglia: scrive i suoi punti
                // e basta, lavoro troppo breve perché valga il costo di
                // schedulare un task. Si ricorre inline.
                if (cw->count <= static_cast<size_t>(params_.leafMax)) {
                    if (!buildRange(dst, src, cw->begin, cw->count, cw->bmin, cw->bmax,
                                    taskLevel, cw->idx))
                        ok.store(false, std::memory_order_relaxed);
                    continue;
                }
#pragma omp task firstprivate(cw, taskLevel, taskOk)
                {
                    // "children" resta vivo fino al taskwait sotto, quindi il
                    // puntatore cw è valido per tutta la durata del task.
                    if (!taskOk->load(std::memory_order_relaxed)
                        || !buildRange(dst, src, cw->begin, cw->count, cw->bmin, cw->bmax,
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

    // Caso sequenziale (figlio unico, o build senza OpenMP).
    for (int c = 0; c < nChildren; ++c) {
        const ChildWork& cw = children[c];
        if (!buildRange(dst, src, cw.begin, cw.count, cw.bmin, cw.bmax, childLevel, cw.idx))
            return false;
    }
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
    BuildMetrics::mark(buildMetrics_, "bbox");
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

    BuildMetrics::mark(buildMetrics_, "output setup");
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

    BuildMetrics::mark(buildMetrics_, "octree build");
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

    BuildMetrics::mark(buildMetrics_, "finalize");
    QString finErr;
    if (!finalizeOutput(outPath, &finErr)) { qWarning() << finErr; return false; }
    return true;
}

// ── Spill files ──────────────────────────────────────────────────────────────
//   buildStreaming's temporary files, records in the order the points
//   arrived: each Point3f followed by its attribute record, or — when the
//   build has a PointDecoder — the attribute record alone.

// Reads a spill back into memory and deletes it. Dropping each spill as soon
// as it is consumed keeps spill and output from both being full-size on disk.
//   With a decoder the spill holds the attribute record alone: it is read
//   straight into the attribute array and the points are rebuilt from it.
static bool loadSpill(const QString& path, uint32_t attrStride, RawPts& out,
                      const OocCloud::PointDecoder& decode)
{
    const bool   compact = attrStride && decode;
    const size_t recLen  = (compact ? 0 : sizeof(Point3f)) + attrStride;

    const QByteArray name = QFile::encodeName(path);
    std::FILE* sf = std::fopen(name.constData(), "rb");
    if (!sf) return false;
    const size_t nRec = static_cast<size_t>(QFileInfo(path).size()) / recLen;
    // Not zero-filled: every slot is overwritten by the read below.
    out.allocate(nRec, attrStride);

    bool ok = true;
    if (compact) {
        ok = std::fread(out.attr.get(), attrStride, nRec, sf) == nRec;
        if (ok) {
            constexpr size_t DECODE_BLOCK = size_t{1} << 16;
            runBlocks((nRec + DECODE_BLOCK - 1) / DECODE_BLOCK, [&](size_t b) {
                const size_t lo = b * DECODE_BLOCK, hi = std::min(nRec, lo + DECODE_BLOCK);
                decode(out.attr.get() + lo * attrStride, attrStride, hi - lo, out.xyz.get() + lo);
            });
        }
    } else if (attrStride == 0) {
        // Geometry only: the spill IS the point array, read straight into it.
        ok = std::fread(out.xyz.get(), sizeof(Point3f), nRec, sf) == nRec;
    } else {
        // In blocks: a whole-file raw buffer would be a second copy of the
        // cell, the very peak the streaming build exists to avoid.
        constexpr size_t READ_RECS = 1u << 16;
        std::vector<uint8_t> raw(READ_RECS * recLen);
        for (size_t done = 0; ok && done < nRec; ) {
            const size_t chunk = std::min(READ_RECS, nRec - done);
            if (std::fread(raw.data(), recLen, chunk, sf) != chunk) { ok = false; break; }
            for (size_t i = 0; i < chunk; ++i) {
                const uint8_t* rec = raw.data() + i * recLen;
                std::memcpy(&out.xyz[done + i], rec, sizeof(Point3f));
                std::memcpy(out.attr.get() + (done + i) * attrStride,
                            rec + sizeof(Point3f), attrStride);
            }
            done += chunk;
        }
    }
    std::fclose(sf);
    if (!ok) return false;
    std::remove(name.constData());
    return true;
}

// Asks the OS to start reading `path` into its page cache now and returns
// at once. buildStreaming uses it to fetch the next wave's sector files while
// the current wave is still building and writing, so the disk does not sit
// idle between the two. Costs no process memory; a no-op where unsupported.
static void readAhead(const QString& path)
{
#if defined(__APPLE__) || defined(__linux__)
    const int fd = ::open(QFile::encodeName(path).constData(), O_RDONLY);
    if (fd < 0) return;
#if defined(__APPLE__)
    struct stat sb;
    if (::fstat(fd, &sb) == 0) {
        for (off_t off = 0; off < sb.st_size; ) {
            radvisory ra{};
            ra.ra_offset = off;
            ra.ra_count  = static_cast<int>(std::min<off_t>(sb.st_size - off, off_t{1} << 30));
            if (::fcntl(fd, F_RDADVISE, &ra) == -1) break;
            off += ra.ra_count;
        }
    }
#else
    ::posix_fadvise(fd, 0, 0, POSIX_FADV_WILLNEED);
#endif
    ::close(fd);
#else
    (void)path;
#endif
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

// ── Streaming build: plan, route, build ──────────────────────────────────────
//
//   For files whose point data does not fit in RAM. The octree is built in
//   two parts:
//
//   - the PLAN: the top of the tree, decided before anything is built. Each
//     plan cell is either a PIECE — a cell small enough to load whole, whose
//     points are routed to one temporary file and later built in memory by
//     the same buildNode() as the in-memory path — or a VIRTUAL node, split
//     into its 8 octants. A virtual node's sample is not drawn when its
//     points stream past (its children are not known yet) but assembled at
//     the end from a quota every piece below it gives up when it is loaded,
//     proportional to the piece's size: the same uniform draw over the
//     subtree that buildNode makes, taken in parts.
//
//   - the PIECES, built in waves of as many as fit the memory budget.
//
//   The plan comes from point counts per region. With a prescan (uncompressed
//   LAS: a second read is cheap) they are known before pass 1, which then
//   bins every point straight into its final piece. Without one, pass 1 bins
//   into 64 fixed cells, and only those that turn out too large are counted
//   from their own file and split into pieces, in one pass each. Either way
//   no point is written to a temporary file more than twice, where the
//   previous level-by-level split rewrote a skewed survey's largest regions
//   up to three times.

namespace {

struct PlanCell {
    float   bmin[3], bmax[3], c[3];
    int     level    = 0;
    int     child[8] = {-1, -1, -1, -1, -1, -1, -1, -1};
    bool    piece    = true;
    int64_t count    = 0;    // pieces: points routed to it; virtual: subtree total
    int     nodeIdx  = -1;
    QString path;            // pieces only
};
using Plan = std::vector<PlanCell>;

PlanCell makeCell(const float bmin[3], const float bmax[3], int level)
{
    PlanCell c;
    for (int k = 0; k < 3; ++k) {
        c.bmin[k] = bmin[k];
        c.bmax[k] = bmax[k];
        c.c[k]    = (bmin[k] + bmax[k]) * 0.5f;   // the split plane buildNode uses
    }
    c.level = level;
    return c;
}

// Same comparison as buildNode's octKey, so a point routed into a piece lies
// in the box buildNode will give that piece.
inline int octantOf(const PlanCell& c, const Point3f& p)
{
    return ((p.x >= c.c[0]) ? 1 : 0) | ((p.y >= c.c[1]) ? 2 : 0) | ((p.z >= c.c[2]) ? 4 : 0);
}

inline int routeOf(const Plan& plan, int from, const Point3f& p)
{
    int i = from;
    while (!plan[static_cast<size_t>(i)].piece)
        i = plan[static_cast<size_t>(i)].child[octantOf(plan[static_cast<size_t>(i)], p)];
    return i;
}

// Turns cell i into a virtual node with 8 piece children; the boxes are the
// bisection buildNode computes, bit for bit.
void splitCell(Plan& plan, int i, const QString& dir, int& fileSeq)
{
    PlanCell parent = plan[static_cast<size_t>(i)];
    parent.piece = false;
    parent.path.clear();
    for (int o = 0; o < 8; ++o) {
        float mn[3], mx[3];
        for (int k = 0; k < 3; ++k) {
            const bool hi = (o >> k) & 1;
            mn[k] = hi ? parent.c[k] : parent.bmin[k];
            mx[k] = hi ? parent.bmax[k] : parent.c[k];
        }
        PlanCell ch = makeCell(mn, mx, parent.level + 1);
        ch.path = dir + QString("/%1.bin").arg(fileSeq++);
        parent.child[o] = static_cast<int>(plan.size());
        plan.push_back(std::move(ch));
    }
    plan[static_cast<size_t>(i)] = std::move(parent);
}

// Point counts over a cell's box, 8^depth bins in Morton order (octant digit
// order x|y<<1|z<<2, as octantOf), so every sub-cell down to `depth` levels
// is one contiguous range of bins. Bins are found by quantizing, not by
// bisecting: a point on a split plane may be counted one bin off, which only
// makes a plan estimate slightly wrong — the routing that follows is exact.
struct Histogram {
    static constexpr int DEPTH = 6;               // 262 144 bins, 2 MB
    float base[3], inv[3];
    std::vector<uint64_t> prefix;                 // prefix[i] = Σ bins[0, i)

    void init(const PlanCell& cell)
    {
        const float n = static_cast<float>(1 << DEPTH);
        for (int k = 0; k < 3; ++k) {
            base[k] = cell.bmin[k];
            const float ext = cell.bmax[k] - cell.bmin[k];
            inv[k] = ext > 0 ? n / ext : 0.0f;
        }
    }
    size_t binOf(const Point3f& p) const
    {
        constexpr int top = (1 << DEPTH) - 1;
        const float v[3] = {p.x, p.y, p.z};
        int q[3];
        for (int k = 0; k < 3; ++k)
            q[k] = std::clamp(static_cast<int>((v[k] - base[k]) * inv[k]), 0, top);
        size_t m = 0;
        for (int b = DEPTH - 1; b >= 0; --b)
            m = (m << 3) | static_cast<size_t>(((q[0] >> b) & 1) | (((q[1] >> b) & 1) << 1)
                                               | (((q[2] >> b) & 1) << 2));
        return m;
    }
    void finish(const std::vector<std::vector<uint64_t>>& perThread)
    {
        const size_t nb = size_t{1} << (3 * DEPTH);
        prefix.assign(nb + 1, 0);
        for (size_t b = 0; b < nb; ++b) {
            uint64_t s = 0;
            for (const auto& t : perThread) s += t[b];
            prefix[b + 1] = prefix[b] + s;
        }
    }
    // Points in the sub-cell whose octant digits (from the histogram's cell
    // down) are `morton`, `rel` levels below it.
    uint64_t count(uint64_t morton, int rel) const
    {
        const int sh = 3 * (DEPTH - rel);
        return prefix[(morton + 1) << sh] - prefix[morton << sh];
    }
};

// Bins a stream of positions into a histogram, one private bin array per
// thread (summed once, at the end: counts do not depend on the threads).
struct HistogramBuilder {
    Histogram&                         h;
    std::vector<std::vector<uint64_t>> perThread;
    int                                threads;

    HistogramBuilder(Histogram& hist, int nThreads) : h(hist), threads(std::max(1, nThreads))
    {
        perThread.assign(static_cast<size_t>(threads),
                         std::vector<uint64_t>(size_t{1} << (3 * Histogram::DEPTH), 0));
    }
    void add(const Point3f* pts, size_t n)
    {
#if defined(_OPENMP)
#pragma omp parallel num_threads(threads) if(n >= 65536)
        {
            auto& bins = perThread[static_cast<size_t>(omp_get_thread_num())];
#pragma omp for schedule(static)
            for (int64_t i = 0; i < static_cast<int64_t>(n); ++i)
                ++bins[h.binOf(pts[i])];
        }
#else
        auto& bins = perThread[0];
        for (size_t i = 0; i < n; ++i) ++bins[h.binOf(pts[i])];
#endif
    }
    void finish() { h.finish(perThread); perThread.clear(); }
};

// Streams a spill file in chunks: the next chunk is read on another thread
// while fn(records, points, n) runs on this one; points are decoded in
// parallel when the records do not carry them.
bool forEachSpillChunk(const QString& path, int64_t count, uint32_t stride, size_t recLen,
                       const OocCloud::PointDecoder& decode, int threads,
                       const std::function<void(const uint8_t*, const Point3f*, size_t)>& fn)
{
    const bool   compact = stride && decode;
    const QByteArray name = QFile::encodeName(path);
    std::FILE* in = std::fopen(name.constData(), "rb");
    if (!in) return count == 0;

    constexpr size_t CHUNK = size_t{1} << 18;
    constexpr size_t BLOCK = size_t{1} << 15;
    std::vector<uint8_t> rawA(CHUNK * recLen), rawB(CHUNK * recLen);
    std::vector<uint8_t>* cur = &rawA;
    std::vector<uint8_t>* nxt = &rawB;
    std::vector<Point3f> pts(CHUNK);
    auto readChunk = [in, recLen](std::vector<uint8_t>* b, size_t want) {
        return std::fread(b->data(), recLen, want, in);
    };

    bool    ok   = true;
    int64_t done = 0;
    size_t  got  = readChunk(cur, static_cast<size_t>(std::min<int64_t>(CHUNK, count)));
    while (got > 0) {
        if (static_cast<int64_t>(got) != std::min<int64_t>(CHUNK, count - done)) { ok = false; break; }
        const int64_t after = count - done - static_cast<int64_t>(got);
        std::future<size_t> next;
        if (after > 0)
            next = std::async(std::launch::async, readChunk, nxt,
                              static_cast<size_t>(std::min<int64_t>(CHUNK, after)));
        const uint8_t* raw = cur->data();
        const int64_t  nb  = static_cast<int64_t>((got + BLOCK - 1) / BLOCK);
#pragma omp parallel for schedule(static) num_threads(threads) if(nb > 1)
        for (int64_t b = 0; b < nb; ++b) {
            const size_t lo = static_cast<size_t>(b) * BLOCK, hi = std::min(got, lo + BLOCK);
            if (compact) decode(raw + lo * recLen, stride, hi - lo, pts.data() + lo);
            else for (size_t i = lo; i < hi; ++i) std::memcpy(&pts[i], raw + i * recLen, sizeof(Point3f));
        }
        fn(raw, pts.data(), got);
        done += static_cast<int64_t>(got);
        got = next.valid() ? next.get() : 0;
        std::swap(cur, nxt);
    }
    std::fclose(in);
    return ok && done == count;
}

// fn(b) for b in [0, nb), split across `threads`. A plain function rather
// than a pragma inside each caller: the callers are templates taking lambdas,
// and keeping the parallel region out of them keeps OpenMP's outlining away
// from captured-by-reference template arguments.
void parallelBlocks(int64_t nb, int threads, const std::function<void(int64_t)>& fn)
{
#pragma omp parallel for schedule(static) num_threads(threads) if(nb > 1)
    for (int64_t b = 0; b < nb; ++b) fn(b);
}

// Sorts a chunk of records by destination and hands it to a SpillWriter:
// a counting sort in fixed blocks, so each destination receives its records
// in input order whatever ran each block. keyOf(i) gives record i's slot in
// the writer, or -1 to drop it.
class RecordRouter {
public:
    // (Not "slots": that is a Qt keyword macro and expands to nothing.)
    explicit RecordRouter(size_t nSlots, int threads) : slots_(nSlots), threads_(threads) {}

    template <class KeyOf, class CopyRec>
    void route(size_t n, size_t recLen, SpillWriter& out, KeyOf keyOf, CopyRec copyRec,
               std::vector<int64_t>& slotCounts)
    {
        constexpr size_t BLOCK = size_t{1} << 15;
        const int64_t nb = static_cast<int64_t>((n + BLOCK - 1) / BLOCK);
        keys_.resize(n);
        blk_.assign(static_cast<size_t>(nb) * slots_, 0);

        parallelBlocks(nb, threads_, [&](int64_t b) {
            int64_t* c = blk_.data() + static_cast<size_t>(b) * slots_;
            const size_t lo = static_cast<size_t>(b) * BLOCK, hi = std::min(n, lo + BLOCK);
            for (size_t i = lo; i < hi; ++i) {
                const int32_t k = keyOf(i);
                keys_[i] = k;
                if (k >= 0) ++c[k];
            }
        });

        start_.assign(slots_ + 1, 0);
        int64_t acc = 0;
        for (size_t s = 0; s < slots_; ++s) {
            start_[s] = acc;
            int64_t cnt = 0;
            for (int64_t b = 0; b < nb; ++b) {
                int64_t& v = blk_[static_cast<size_t>(b) * slots_ + s];
                const int64_t c = v;
                v = acc + cnt;
                cnt += c;
            }
            slotCounts[s] += cnt;
            acc += cnt;
        }
        start_[slots_] = acc;
        buf_.ensure(static_cast<size_t>(acc) * recLen);
        uint8_t* dst = buf_.data.get();

        parallelBlocks(nb, threads_, [&](int64_t b) {
            int64_t* pos = blk_.data() + static_cast<size_t>(b) * slots_;
            const size_t lo = static_cast<size_t>(b) * BLOCK, hi = std::min(n, lo + BLOCK);
            for (size_t i = lo; i < hi; ++i)
                if (keys_[i] >= 0)
                    copyRec(dst + static_cast<size_t>(pos[keys_[i]]++) * recLen, i);
        });

        for (size_t s = 0; s < slots_; ++s)
            if (start_[s + 1] > start_[s])
                runs_.push_back({static_cast<uint32_t>(s),
                                 static_cast<uint64_t>(start_[s]) * recLen,
                                 static_cast<uint64_t>(start_[s + 1] - start_[s]) * recLen});
        out.submit(buf_, runs_);
    }

private:
    size_t                        slots_;
    int                           threads_;
    std::vector<int32_t>          keys_;
    std::vector<int64_t>          blk_, start_;
    SpillWriter::Buffer           buf_;
    std::vector<SpillWriter::Run> runs_;
};

// Raises the open-file limit so pass 1 can keep one file per piece open.
// Returns how many files may be open at once for pieces.
int pieceFileLimit()
{
#if defined(_WIN32)
    return 500;   // CRT stdio default is 512 streams
#else
    struct rlimit rl{};
    if (getrlimit(RLIMIT_NOFILE, &rl) == 0) {
        rlim_t want = 10240;
        if (rl.rlim_max != RLIM_INFINITY) want = std::min<rlim_t>(want, rl.rlim_max);
        if (rl.rlim_cur < want) {
            rl.rlim_cur = want;
            setrlimit(RLIMIT_NOFILE, &rl);
            getrlimit(RLIMIT_NOFILE, &rl);
        }
        return static_cast<int>(std::max<rlim_t>(64, rl.rlim_cur > 256 ? rl.rlim_cur - 128 : rl.rlim_cur / 2));
    }
    return 128;
#endif
}

} // namespace

bool OocCloud::buildStreaming(const QString& outPath,
                              const float rawBmin[3], const float rawBmax[3],
                              std::function<bool(BatchCb, QString*)> readerFn,
                              QString* error,
                              const OocBuildParams& params,
                              const OocSourceInfo& src,
                              PointDecoder decode,
                              PrescanFn prescan)
{
    // Validated up front: the streaming path writes its temporary files before
    // it would otherwise discover a bad parameter pair.
    QString paramErr;
    if (!validateBuildParams(params, &paramErr)) {
        if (error) *error = "Invalid build parameters: " + paramErr;
        return false;
    }
    params_ = params;

    // bmin/bmax arrivano da CloudReader::peekBbox (letti dall'header del file,
    // senza aprire i punti): il margine di 0.001 evita che un punto esattamente
    // sul bordo della bbox finisca fuori per un errore di arrotondamento float.
    float bmin[3] = { rawBmin[0]-0.001f, rawBmin[1]-0.001f, rawBmin[2]-0.001f };
    float bmax[3] = { rawBmax[0]+0.001f, rawBmax[1]+0.001f, rawBmax[2]+0.001f };

    // ── Spill record layout ──────────────────────────────────────────────────
    //   A piece file stores points and attributes INTERLEAVED — 16 bytes of
    //   Point3f followed by attrStride bytes of attributes — or, with a decoder
    //   (see PointDecoder), the attribute record ALONE, the point being rebuilt
    //   from it when the file is read back. The choice is made on the first
    //   batch, once the decoder has been checked against the reader's own
    //   points; recLen is fixed from then on.
    const uint32_t attrStride = src.attrRecordStride();
    spillDecode_ = attrStride ? std::move(decode) : PointDecoder{};
    size_t recLen        = sizeof(Point3f) + attrStride;
    bool   layoutFixed   = false;
    bool   decodeMismatch = false;

    // Cartella temporanea accanto al .ooc finale (stesso filesystem). Viene
    // ripulita automaticamente alla distruzione di tmpDir.
    QTemporaryDir tmpDir(QFileInfo(outPath).absolutePath() + "/.ooc_tmp_XXXXXX");
    if (!tmpDir.isValid()) {
        if (error) *error = "Cannot create temp directory next to " + outPath;
        return false;
    }
    const QString dir = tmpDir.path();
    int fileSeq = 0;

    // ── Memory budget ────────────────────────────────────────────────────────
    // Un pezzo in costruzione occupa circa 2× i byte dei suoi punti (i due
    // buffer alternati di buildNode), punti 16 B PIÙ attributi: è con questo
    // che si decide se un pezzo sta in memoria, e quanti per ondata.
    constexpr double  MEMORY_SAFETY_FACTOR  = 0.5;
    constexpr int64_t FALLBACK_BUDGET_BYTES = 1'000'000'000LL;
    const int64_t PEAK_BYTES_PER_POINT =
        2 * (static_cast<int64_t>(sizeof(Point3f)) + static_cast<int64_t>(attrStride));
    int64_t memBudget;
    {
        const int64_t availMem = CloudReader::reclaimableSystemMemoryBytes();
        memBudget = (availMem > 0)
            ? static_cast<int64_t>(static_cast<double>(availMem) * MEMORY_SAFETY_FACTOR)
            : FALLBACK_BUDGET_BYTES;
        // Replaces the measured budget, so the splitting paths can be
        // exercised on a small file and compared with an in-memory build.
        if (const char* mb = std::getenv("OOC_BUILD_MEM_BUDGET_MB"))
            memBudget = std::max<int64_t>(1, std::atoll(mb)) * 1024 * 1024;
    }
    auto fits = [&](int64_t count, int level, double margin) {
        return loadableCell(static_cast<int64_t>(static_cast<double>(count) / margin),
                            level, memBudget, attrStride, params_);
    };
    constexpr double PLAN_MARGIN = 0.9;   // headroom for the histogram's estimate
    const int maxThreads = builderThreadCount();
    const int fileLimit  = pieceFileLimit();

    // Testing knob, like OOC_BUILD_MEM_BUDGET_MB: forces the path a source
    // without a prescan (LAZ, E57) takes, on a LAS.
    if (std::getenv("OOC_BUILD_NO_PRESCAN")) prescan = {};

    // ── Plan ─────────────────────────────────────────────────────────────────
    Plan plan;
    plan.push_back(makeCell(bmin, bmax, 0));
    plan[0].path = dir + QString("/%1.bin").arg(fileSeq++);   // used if the whole cloud is one piece

    // Refines `cell` from a histogram taken over `base`: a cell that does not
    // fit is split, down to the histogram's resolution or the file limit.
    std::function<void(int, const Histogram&, uint64_t, int, int&)> refine =
        [&](int cell, const Histogram& h, uint64_t morton, int rel, int& pieces) {
            const PlanCell& c = plan[static_cast<size_t>(cell)];
            const int64_t n = static_cast<int64_t>(h.count(morton, rel));
            plan[static_cast<size_t>(cell)].count = n;
            if (fits(n, c.level, PLAN_MARGIN) || rel >= Histogram::DEPTH
                || c.level + 1 >= static_cast<int>(params_.maxLevel)
                || pieces + 7 > fileLimit)
                return;
            splitCell(plan, cell, dir, fileSeq);
            pieces += 7;
            for (int o = 0; o < 8; ++o)
                refine(plan[static_cast<size_t>(cell)].child[o], h, morton * 8 + o, rel + 1, pieces);
        };

    if (prescan) {
        // Uncompressed LAS: count every region first, so pass 1 can bin into
        // pieces that already fit.
        BuildMetrics::mark(buildMetrics_, "prescan");
        Histogram h;
        h.init(plan[0]);
        HistogramBuilder hb(h, maxThreads);
        if (!prescan([&](const Point3f* pts, size_t n) { hb.add(pts, n); })) {
            if (error) *error = "Cannot read the source for the planning pass";
            return false;
        }
        hb.finish();
        int pieces = 1;
        refine(0, h, 0, 0, pieces);
    } else {
        // Without counts: the fixed 64-cell split (two levels), refined after
        // pass 1 where a cell turns out too large.
        splitCell(plan, 0, dir, fileSeq);
        for (int o = 0; o < 8; ++o) splitCell(plan, plan[0].child[o], dir, fileSeq);
    }

    // Pieces indexed for the writers. A cell is routed by descending the plan,
    // so the piece list and its slot map are all a router needs.
    auto collectPieces = [&](int from, std::vector<int>& pieces) {
        std::vector<int> stack{from};
        while (!stack.empty()) {
            const int i = stack.back(); stack.pop_back();
            if (plan[static_cast<size_t>(i)].piece) { pieces.push_back(i); continue; }
            for (int o = 7; o >= 0; --o) stack.push_back(plan[static_cast<size_t>(i)].child[o]);
        }
    };

    // ── Pass 1: stream the source, bin each point into its piece ─────────────
    // Ogni batch viene ordinato per pezzo con un counting sort in un unico
    // buffer e consegnato al writer, che lo scrive mentre qui si smista il
    // batch successivo: chi legge non aspetta il disco, il disco non aspetta
    // lo smistamento.
    std::vector<int> pass1Pieces;
    collectPieces(0, pass1Pieces);
    std::vector<int32_t> slotOfCell(plan.size(), -1);
    for (size_t s = 0; s < pass1Pieces.size(); ++s)
        slotOfCell[static_cast<size_t>(pass1Pieces[s])] = static_cast<int32_t>(s);

    qInfo() << "buildStreaming: plan" << (prescan ? "from prescan," : "fixed (no prescan),")
            << pass1Pieces.size() << "pieces, budget" << memBudget / (1024*1024) << "MB";

    BuildMetrics::mark(buildMetrics_, "pass 1: read + bin");
    SpillWriter spill;
    {
        std::vector<QString> paths;
        for (int c : pass1Pieces) paths.push_back(plan[static_cast<size_t>(c)].path);
        spill.open(paths);
    }
    RecordRouter router(pass1Pieces.size(), maxThreads);
    std::vector<int64_t> pass1Counts(pass1Pieces.size(), 0);

    // Whether the decoder rebuilds batch.xyz[i] bit-exactly, for i in [0, n)
    // by `step`: on the whole first batch before choosing the compact layout,
    // then on a sparse subset of every later one — a decoder that drifted
    // would otherwise corrupt the file without any error.
    auto decoderAgrees = [&](const PointSet& batch, size_t step) {
        Point3f p;
        for (size_t i = 0; i < batch.size(); i += step) {
            spillDecode_(batch.attrAt(i), attrStride, 1, &p);
            if (std::memcmp(&p, &batch.xyz[i], sizeof(Point3f)) != 0) return false;
        }
        return true;
    };

    int64_t totalN = 0;
    bool    strideMismatch = false;
    bool readOk = readerFn(
        [&](PointSet&& batch, int64_t /*total*/) {
            // A batch whose stride disagrees with the header being written would
            // desynchronise every attribute record after it: refuse the build.
            if (batch.stride != attrStride) {
                qWarning() << "buildStreaming: reader emitted stride" << batch.stride
                           << "but source declares" << attrStride << "— aborting";
                strideMismatch = true;
                return;
            }
            if (batch.empty() || decodeMismatch || spill.failed()) return;
            if (!layoutFixed) {
                if (spillDecode_ && !decoderAgrees(batch, 1)) {
                    qWarning() << "buildStreaming: point decoder disagrees with the reader;"
                                  " keeping the full record in the temporary files";
                    spillDecode_ = {};
                }
                recLen      = (spillDecode_ ? 0 : sizeof(Point3f)) + attrStride;
                layoutFixed = true;
            } else if (spillDecode_ && !decoderAgrees(batch, 4093)) {
                decodeMismatch = true;   // records already on disk lack their point
                return;
            }
            const size_t ptLen = recLen - attrStride;
            router.route(batch.size(), recLen, spill,
                [&](size_t i) { return slotOfCell[static_cast<size_t>(routeOf(plan, 0, batch.xyz[i]))]; },
                [&](uint8_t* rec, size_t i) {
                    if (ptLen) std::memcpy(rec, &batch.xyz[i], sizeof(Point3f));
                    if (attrStride) std::memcpy(rec + ptLen, batch.attrAt(i), attrStride);
                },
                pass1Counts);
            totalN += static_cast<int64_t>(batch.size());
        },
        error);
    const bool spillOk = spill.finish();

    if (!readOk) return false;
    if (strideMismatch) {
        if (error) *error = "Reader emitted attribute records of the wrong size";
        return false;
    }
    if (decodeMismatch) {
        if (error) *error = "Point decoder disagrees with the reader part-way through the file";
        return false;
    }
    if (!spillOk) {
        if (error) *error = "I/O error writing the temporary files (disk full?)";
        return false;
    }
    if (totalN == 0) {
        if (error) *error = "The source contains no points";
        return false;
    }
    for (size_t s = 0; s < pass1Pieces.size(); ++s)
        plan[static_cast<size_t>(pass1Pieces[s])].count = pass1Counts[s];

    qInfo() << "buildStreaming: binned" << totalN << "pts into" << pass1Pieces.size()
            << "pieces," << recLen << "B/record"
            << (spillDecode_ ? "(point rebuilt from record)" : "");

    // ── Split the pieces that turned out too large ───────────────────────────
    // Exact counts now. A piece over the budget is counted from its own file
    // (one read), planned like the source was, and its records routed into
    // the new pieces (one more read, one write). Repeats for the rare piece a
    // histogram at that resolution still cannot bring under the budget.
    BuildMetrics::mark(buildMetrics_, "pass 2: split on disk");
    int splitCount = 0;
    {
        std::vector<int> work;
        for (int c : pass1Pieces)
            if (!fits(plan[static_cast<size_t>(c)].count, plan[static_cast<size_t>(c)].level, 1.0))
                work.push_back(c);
        while (!work.empty()) {
            const int cell = work.back(); work.pop_back();
            const PlanCell base = plan[static_cast<size_t>(cell)];
            if (base.level + 1 >= static_cast<int>(params_.maxLevel)) continue;   // leaf anyway

            Histogram h;
            h.init(base);
            {
                HistogramBuilder hb(h, maxThreads);
                if (!forEachSpillChunk(base.path, base.count, attrStride, recLen, spillDecode_, maxThreads,
                        [&](const uint8_t*, const Point3f* pts, size_t n) { hb.add(pts, n); })) {
                    if (error) *error = "I/O error reading a temporary file";
                    return false;
                }
                hb.finish();
            }
            int pieces = 1;
            // The piece itself must split, whatever the estimate says: its
            // exact count is already known not to fit.
            splitCell(plan, cell, dir, fileSeq);
            pieces += 7;
            for (int o = 0; o < 8; ++o)
                refine(plan[static_cast<size_t>(cell)].child[o], h, static_cast<uint64_t>(o), 1, pieces);

            std::vector<int> sub;
            collectPieces(cell, sub);
            std::vector<int32_t> slot(plan.size(), -1);
            for (size_t s = 0; s < sub.size(); ++s) slot[static_cast<size_t>(sub[s])] = static_cast<int32_t>(s);
            SpillWriter out;
            {
                std::vector<QString> paths;
                for (int c : sub) paths.push_back(plan[static_cast<size_t>(c)].path);
                out.open(paths);
            }
            RecordRouter rr(sub.size(), maxThreads);
            std::vector<int64_t> subCounts(sub.size(), 0);
            const bool readOk2 = forEachSpillChunk(base.path, base.count, attrStride, recLen, spillDecode_,
                maxThreads, [&](const uint8_t* raw, const Point3f* pts, size_t n) {
                    rr.route(n, recLen, out,
                        [&](size_t i) { return slot[static_cast<size_t>(routeOf(plan, cell, pts[i]))]; },
                        [&](uint8_t* rec, size_t i) { std::memcpy(rec, raw + i * recLen, recLen); },
                        subCounts);
                });
            if (!out.finish() || !readOk2) {
                if (error) *error = "I/O error splitting a temporary file (disk full?)";
                return false;
            }
            std::remove(QFile::encodeName(base.path).constData());
            ++splitCount;

            qInfo() << "    split on disk: level" << base.level << base.count << "pts ->"
                    << sub.size() << "pieces";
            for (size_t s = 0; s < sub.size(); ++s) {
                PlanCell& pc = plan[static_cast<size_t>(sub[s])];
                pc.count = subCounts[s];
                if (!fits(pc.count, pc.level, 1.0)) work.push_back(sub[s]);
            }
        }
    }

    // ── Subtree totals, node bound, output ───────────────────────────────────
    // Children always come after their parent in `plan`, so one reverse sweep
    // sums the virtual nodes.
    for (size_t i = plan.size(); i-- > 0; ) {
        PlanCell& c = plan[i];
        if (c.piece) continue;
        c.count = 0;
        for (int o = 0; o < 8; ++o) c.count += plan[static_cast<size_t>(c.child[o])].count;
    }

    std::vector<int> pieces;            // non-empty pieces, plan order
    std::vector<int> virtuals;          // non-empty virtual nodes, plan order
    for (size_t i = 0; i < plan.size(); ++i) {
        if (plan[i].count == 0) continue;
        (plan[i].piece ? pieces : virtuals).push_back(static_cast<int>(i));
    }

    BuildMetrics::mark(buildMetrics_, "setup + plan");
    beginOutput(src, static_cast<uint64_t>(totalN), bmin, bmax);

    // treeNodeBound() is distribution-independent, so summing it over the
    // pieces bounds the whole tree: one value drives the file pre-allocation,
    // the nodes_ sizing (no reallocation under OpenMP) and the overflow check.
    uint64_t maxNodes = virtuals.size() + 16;
    for (int p : pieces)
        maxNodes += treeNodeBound(plan[static_cast<size_t>(p)].count,
                                  plan[static_cast<size_t>(p)].level, params_);
    maxNodes = std::max(maxNodes, uint64_t{4096});
    const uint64_t dataBase = metadataBlockBytes(maxNodes);
    if (!openOutput(outPath, dataBase, error)) return false;

    nodes_.assign(static_cast<size_t>(maxNodes), NodeDesc{});
    if (attrStride_) attrNodes_.assign(static_cast<size_t>(maxNodes), NodeAttrDesc{});
    nodeCursor_.store(0, std::memory_order_relaxed);
    buildFailed_.store(false, std::memory_order_relaxed);
    reserveRegions(dataBase, static_cast<uint64_t>(totalN));

    // Nodes in plan order — the root first, so it is node 0 — and linked now,
    // in serial: childMask is shared by siblings built concurrently later.
    for (size_t i = 0; i < plan.size(); ++i) {
        PlanCell& c = plan[i];
        if (c.count == 0) continue;
        c.nodeIdx = newNode(c.level, c.bmin, c.bmax);
        if (c.nodeIdx < 0) {
            closeOutput();
            if (error) *error = "Node budget exhausted allocating the plan";
            return false;
        }
    }
    for (int v : virtuals) {
        const PlanCell& c = plan[static_cast<size_t>(v)];
        for (int o = 0; o < 8; ++o) {
            const int ch = plan[static_cast<size_t>(c.child[o])].nodeIdx;
            if (ch < 0) continue;
            nodes_[c.nodeIdx].childIdx[o] = ch;
            nodes_[c.nodeIdx].childMask  |= static_cast<uint8_t>(1 << o);
        }
    }

    // ── Quotas: each virtual node's sample, as shares of its pieces ──────────
    // Top-down, so a node draws from what its ancestors left. A node takes
    // min(internalMax, available) points, split among its pieces in
    // proportion to what each still has (largest remainder, ties by plan
    // order: deterministic). Every piece keeps at least one point, so every
    // node allocated above has a subtree to point to.
    struct Share { int virt; int64_t count; };
    std::vector<std::vector<Share>> shares(plan.size());
    std::vector<int64_t> avail(plan.size(), 0);
    for (int p : pieces) avail[static_cast<size_t>(p)] = plan[static_cast<size_t>(p)].count - 1;
    {
        std::vector<int> under;
        std::vector<std::pair<double, int>> rem;
        for (int v : virtuals) {
            under.clear();
            collectPieces(v, under);
            int64_t total = 0;
            for (int p : under) total += avail[static_cast<size_t>(p)];
            const int64_t k = std::min<int64_t>(params_.internalMax, total);
            if (k <= 0) continue;
            int64_t given = 0;
            rem.clear();
            for (int p : under) {
                const int64_t a = avail[static_cast<size_t>(p)];
                if (a <= 0) continue;
                const double exact = static_cast<double>(k) * static_cast<double>(a) / static_cast<double>(total);
                const int64_t s = std::min<int64_t>(a, static_cast<int64_t>(exact));
                if (s > 0) shares[static_cast<size_t>(p)].push_back({v, s});
                avail[static_cast<size_t>(p)] -= s;
                given += s;
                rem.push_back({exact - static_cast<double>(s), p});
            }
            std::stable_sort(rem.begin(), rem.end(),
                             [](const auto& a, const auto& b) { return a.first > b.first; });
            for (size_t r = 0; given < k && r < rem.size(); ++r) {
                const int p = rem[r].second;
                if (avail[static_cast<size_t>(p)] <= 0) continue;
                auto& sh = shares[static_cast<size_t>(p)];
                if (!sh.empty() && sh.back().virt == v) ++sh.back().count;
                else sh.push_back({v, 1});
                --avail[static_cast<size_t>(p)];
                ++given;
            }
        }
    }

    // ── Pass 2: build the pieces, in waves that fit the budget ───────────────
    // Dal più grande al più piccolo: avviare per primi i pezzi lunghi accorcia
    // la coda finale in cui pochi thread lavorano ancora. Un'ondata somma i
    // picchi dei suoi pezzi entro il budget, al massimo uno per thread.
    std::vector<int> order = pieces;
    std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
        return plan[static_cast<size_t>(a)].count > plan[static_cast<size_t>(b)].count;
    });
    std::vector<std::vector<int>> waves;
    {
        std::vector<int> cur;
        int64_t curBytes = 0;
        for (int p : order) {
            const int64_t need = plan[static_cast<size_t>(p)].count * PEAK_BYTES_PER_POINT;
            if (!cur.empty()
                && (curBytes + need > memBudget || static_cast<int>(cur.size()) >= maxThreads)) {
                waves.push_back(std::move(cur));
                cur.clear();
                curBytes = 0;
            }
            cur.push_back(p);
            curBytes += need;
        }
        if (!cur.empty()) waves.push_back(std::move(cur));
    }
    qInfo() << "buildStreaming pass 2:" << splitCount << "split(s) on disk;"
            << pieces.size() << "pieces under" << virtuals.size() << "virtual nodes, in"
            << waves.size() << "wave(s), budget" << memBudget / (1024*1024)
            << "MB," << maxThreads << "threads";

    // Points each piece gives to each of its virtual ancestors, by share.
    std::vector<std::vector<PointSet>> contrib(plan.size());

    // Read-ahead of the next wave: issued by whichever piece of the current
    // wave finishes LOADING last, so it never competes with the current
    // wave's own reads, only overlaps its build and writes. Page cache only.
    std::atomic<bool> ok{true};
    std::atomic<int>  loadsLeft{0};
    size_t            curWave = 0;
    auto loaded = [&] {
        if (loadsLeft.fetch_sub(1, std::memory_order_acq_rel) == 1 && curWave + 1 < waves.size())
            for (int p : waves[curWave + 1]) readAhead(plan[static_cast<size_t>(p)].path);
    };

    auto buildPiece = [&](int p) {
        const PlanCell& c = plan[static_cast<size_t>(p)];
        if (!ok.load(std::memory_order_relaxed)) { loaded(); return; }
        RawPts pts;
        const bool loadOk = loadSpill(c.path, attrStride, pts, spillDecode_);
        loaded();
        if (!loadOk || static_cast<int64_t>(pts.n) != c.count) {
            ok.store(false, std::memory_order_relaxed);
            return;
        }

        // The piece's quotas, drawn as ONE uniform sample and then dealt to
        // the ancestors by a shuffled label per point — each ancestor's part
        // is then uniform too, rather than the first points in file (that is,
        // scan) order going to the topmost node. Seeded from the piece's box:
        // the same input always gives the same file.
        const auto& sh = shares[static_cast<size_t>(p)];
        if (!sh.empty()) {
            int64_t total = 0;
            for (const Share& s : sh) total += s.count;
            std::mt19937_64 rng = nodeSampleRng(c.bmin, c.bmax, c.level, kSaltOctantQuota);
            std::vector<int64_t> sel;
            drawSortedSample(total, static_cast<int64_t>(pts.n), rng, sel);
            PointSet taken;
            taken.stride = attrStride;
            pts.n = extractSorted(pts.view(), pts.n, sel, taken);

            std::vector<uint32_t> label;
            label.reserve(static_cast<size_t>(total));
            for (size_t j = 0; j < sh.size(); ++j)
                label.insert(label.end(), static_cast<size_t>(sh[j].count), static_cast<uint32_t>(j));
            std::shuffle(label.begin(), label.end(), rng);

            auto& out = contrib[static_cast<size_t>(p)];
            out.resize(sh.size());
            for (size_t j = 0; j < sh.size(); ++j) {
                out[j].stride = attrStride;
                out[j].reserve(static_cast<size_t>(sh[j].count));
            }
            for (size_t i = 0; i < label.size(); ++i) out[label[i]].append(taken, i);
        }

        if (!buildNode(pts, c.bmin, c.bmax, c.level, c.nodeIdx))
            ok.store(false, std::memory_order_relaxed);
    };

    BuildMetrics::mark(buildMetrics_, "pass 2: build pieces");
    for (curWave = 0; ok.load() && curWave < waves.size(); ++curWave) {
        const auto& wave = waves[curWave];
        const int waveSize = static_cast<int>(wave.size());
        loadsLeft.store(waveSize, std::memory_order_relaxed);
#if defined(_OPENMP)
#pragma omp parallel num_threads(maxThreads)
        {
            // I thread che esauriscono presto il proprio pezzo restano alla
            // barriera implicita di "omp for", dove OpenMP permette loro di
            // eseguire i task generati dalla ricorsione degli altri.
#pragma omp for schedule(dynamic, 1)
            for (int k = 0; k < waveSize; ++k)
                buildPiece(wave[static_cast<size_t>(k)]);
        }
#else
        for (int k = 0; k < waveSize; ++k)
            buildPiece(wave[static_cast<size_t>(k)]);
#endif
    }

    if (buildFailed_.load(std::memory_order_relaxed)) {
        closeOutput();
        if (error) *error = "Node count exceeded estimate during streaming build";
        return false;
    }
    if (!ok.load(std::memory_order_relaxed)) {
        closeOutput();
        if (error) *error = "Building a piece failed (I/O error?)";
        return false;
    }

    // ── Virtual nodes: their samples, assembled from the pieces' shares ──────
    BuildMetrics::mark(buildMetrics_, "skeleton");
    {
        std::vector<int> slotOf(plan.size(), -1);
        std::vector<PointSet> samples(virtuals.size());
        for (size_t j = 0; j < virtuals.size(); ++j) {
            slotOf[static_cast<size_t>(virtuals[j])] = static_cast<int>(j);
            samples[j].stride = attrStride;
        }
        for (int p : pieces) {
            const auto& sh = shares[static_cast<size_t>(p)];
            auto& got = contrib[static_cast<size_t>(p)];
            for (size_t j = 0; j < sh.size() && j < got.size(); ++j) {
                PointSet& dst = samples[static_cast<size_t>(slotOf[static_cast<size_t>(sh[j].virt)])];
                for (size_t i = 0; i < got[j].size(); ++i) dst.append(got[j], i);
                got[j].release();
            }
        }
        for (size_t j = 0; j < virtuals.size(); ++j) {
            if (!writeNodePayload(plan[static_cast<size_t>(virtuals[j])].nodeIdx, samples[j])) {
                closeOutput();
                if (error) *error = "I/O error writing a virtual node's sample";
                return false;
            }
        }
    }

    // ── Finalise: header + index tables over the reserved region ─────────────
    const uint64_t realNodeCount = nodeCursor_.load(std::memory_order_relaxed);
    nodes_.resize(static_cast<size_t>(realNodeCount));
    if (attrStride_) attrNodes_.resize(static_cast<size_t>(realNodeCount));

    BuildMetrics::mark(buildMetrics_, "finalize");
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
    sources_.clear();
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

    // Size of the file as it is now, for the checks below (tellg after a
    // seek to the end; the stream is done with after this).
    f.clear();
    f.seekg(0, std::ios::end);
    const uint64_t fileBytes = f ? static_cast<uint64_t>(f.tellg()) : 0;
    f.close();

        // At this point, nodes_ is a compact on-disk mirror in RAM:
        // each descriptor has child topology + bbox + point blob location.

    // ── Validate the node table before anything dereferences it ──────────────
    //   Every consumer indexes nodes_ by childIdx and reads pointCount points
    //   at dataOffset straight out of the mapping, with no further checks —
    //   that is what makes access cheap. So a truncated copy, an interrupted
    //   import or a damaged table has to be caught here, once: past this
    //   point it would be a crash (or silently wrong geometry) in whichever
    //   tool happened to touch the bad node first.
    {
        const int64_t n = static_cast<int64_t>(hdr_.nodeCount);
        for (int64_t i = 0; i < n; ++i) {
            const NodeDesc& nd = nodes_[static_cast<size_t>(i)];
            const uint64_t bytes = static_cast<uint64_t>(nd.pointCount) * sizeof(Point3f);
            if (nd.pointCount != 0
                && (fileBytes == 0 || nd.dataOffset > fileBytes || bytes > fileBytes - nd.dataOffset)) {
                qWarning() << path << "is truncated or corrupt: node" << i
                           << "places" << nd.pointCount << "points at offset" << nd.dataOffset
                           << "but the file is" << fileBytes << "bytes long";
                nodes_.clear(); attrNodes_.clear(); parentOf_.clear();
                return false;
            }
            for (int c = 0; c < 8; ++c) {
                const int32_t ch = nd.childIdx[c];
                // A child index must name another node; any negative value
                // means "no child". (The root is nobody's child, so 0 is never
                // valid: followed, it would send every traversal round in circles.)
                if (ch >= 0 && (ch == 0 || ch >= n || ch == i)) {
                    qWarning() << path << "has a corrupt node table: node" << i
                               << "names child" << ch << "of" << n << "nodes";
                    nodes_.clear(); attrNodes_.clear(); parentOf_.clear();
                    return false;
                }
            }
        }
        if (n == 0) {
            qWarning() << path << "contains no nodes";
            return false;
        }
    }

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

    if (attrSchema() == OocAttrSchema::Multi) parseSourceList();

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

    const size_t bytes = static_cast<size_t>(nodeAttrBytes(nodeIdx));
    if (bytes == 0) return false;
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
    if (ad.attrOffset + nodeAttrBytes(nodeIdx) > mappedSize_)
        return nullptr;

    return reinterpret_cast<const uint8_t*>(
        static_cast<const char*>(mappedFile_) + ad.attrOffset);
}

uint64_t OocCloud::nodeAttrBytes(int nodeIdx) const
{
    if (nodeIdx < 0 || nodeIdx >= static_cast<int>(attrNodes_.size())) return 0;
    const NodeAttrDesc& ad = attrNodes_[static_cast<size_t>(nodeIdx)];
    return hasSourceRuns() ? static_cast<uint64_t>(ad.blockBytes8) * 8u
                           : static_cast<uint64_t>(ad.attrCount) * hdr_.attrStride;
}

// ── OocCloud::attrRecords ────────────────────────────────────────────────────
//   The one place that knows how a node block maps point index → record. For
//   source runs everything the block says is checked against the source list
//   and the node before it is believed: a run table that disagrees would
//   otherwise send every decoder past the end of the block.
OocAttrRecords OocCloud::attrRecords(int nodeIdx, const uint8_t* block) const
{
    OocAttrRecords r;
    if (nodeIdx < 0 || nodeIdx >= static_cast<int>(attrNodes_.size())) return r;
    const uint32_t n = nodes_[static_cast<size_t>(nodeIdx)].pointCount;
    r.count_ = n;
    r.base_  = block;
    if (n == 0) { r.ok_ = true; return r; }
    if (!block) return r;

    if (!hasSourceRuns()) {
        r.stride_ = hdr_.attrStride;
        r.ok_     = r.stride_ != 0;
        return r;
    }
    if (!isMultiSource()) return r;

    const uint64_t bytes = nodeAttrBytes(nodeIdx);
    if (bytes < 8) return r;
    uint32_t runCount = 0;
    std::memcpy(&runCount, block, 4);
    if (runCount == 0 || runCount > static_cast<uint32_t>(sources_.size())
        || 8u + 8u * static_cast<uint64_t>(runCount) > bytes)
        return r;

    uint64_t offset = 8u + 8u * runCount;
    uint32_t first  = 0;
    int      prev   = -1;
    r.runs_.reserve(runCount);
    for (uint32_t k = 0; k < runCount; ++k) {
        uint16_t src = 0; uint32_t cnt = 0;
        std::memcpy(&src, block + 8 + 8 * k, 2);
        std::memcpy(&cnt, block + 8 + 8 * k + 4, 4);
        if (static_cast<int>(src) <= prev || src >= sources_.size() || cnt == 0
            || cnt > n - first)
            return OocAttrRecords{};
        prev = src;
        OocAttrRecords::Run run;
        run.first  = first;
        run.end    = first + cnt;
        run.stride = sources_[src].recordStride;
        run.source = src;
        run.offset = static_cast<size_t>(offset);
        offset += static_cast<uint64_t>(cnt) * run.stride;
        first  += cnt;
        r.runs_.push_back(run);
    }
    if (first != n || offset != bytes) return OocAttrRecords{};
    r.ok_ = true;
    return r;
}

// ── OocCloud::blob / crsWkt ──────────────────────────────────────────────────

QByteArray OocCloud::blobPayload(size_t i) const
{
    const OocBlobEntry& e = blobDir_[i];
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
        return blobPayload(i);
    }
    return {};
}

QByteArray OocCloud::sourceBlob(int id, uint32_t tag, int sub) const
{
    if (id < 0 || id >= kOocMaxSources) return {};
    const uint32_t hi = static_cast<uint32_t>(id + 1);
    for (size_t i = 0; i < blobDir_.size(); ++i) {
        const OocBlobEntry& e = blobDir_[i];
        if (e.tag != tag || (e.flags >> 16) != hi) continue;
        if (sub >= 0 && (e.flags & 0xFFFFu) != static_cast<uint32_t>(sub)) continue;
        return blobPayload(i);
    }
    return {};
}

QString OocCloud::sourceCrsWkt(int id) const
{
    return QString::fromUtf8(sourceBlob(id, OocBlobTag::Wkt));
}

// ── OocCloud::parseSourceList ────────────────────────────────────────────────
//   The SRCL blob of a multi-source file. A file whose list is missing or
//   inconsistent with the header still opens and draws; it just reports no
//   sources, so nothing downstream reads Multi records with a guessed layout.
void OocCloud::parseSourceList()
{
    sources_.clear();
    const QJsonObject root = QJsonDocument::fromJson(blob(OocBlobTag::SourceList, 0)).object();
    const QJsonArray arr = root.value("sources").toArray();
    const uint32_t recordBytes = static_cast<uint32_t>(root.value("sourceRecordBytes").toInt(-1));
    const bool layoutOk =
        hasSourceRuns() && root.value("layout").toString() == "sourceRuns"
        && root.value("sourceRecordOffset").toInt(-1) == static_cast<int>(kOocMultiRecordHeader)
        && kOocMultiRecordHeader + recordBytes + (hasSourceIndex() ? 8u : 0u) == hdr_.attrStride;
    if (arr.isEmpty() || arr.size() > kOocMaxSources || !layoutOk
        || (hdr_.sourceCount != 0 && hdr_.sourceCount != static_cast<uint32_t>(arr.size()))) {
        qWarning() << path_ << "is a multi-source file with a missing or inconsistent "
                                "source list — per-source attributes will not be available";
        return;
    }

    std::vector<OocSourceDesc> out;
    out.reserve(static_cast<size_t>(arr.size()));
    for (int i = 0; i < arr.size(); ++i) {
        const QJsonObject o = arr[i].toObject();
        OocSourceDesc d;
        d.id             = i;
        d.file           = o.value("file").toString();
        d.path           = o.value("path").toString();
        d.format         = static_cast<OocSourceFormat>(o.value("formatId").toInt());
        d.schema         = static_cast<OocAttrSchema>(o.value("schemaId").toInt());
        d.attrStride     = static_cast<uint32_t>(o.value("attrStride").toInt());
        d.recordStride   = static_cast<uint32_t>(o.value("recordStride").toInt());
        d.canonFieldMask = static_cast<uint32_t>(o.value("canonFieldMask").toInt());
        d.lasRecordLen   = static_cast<uint32_t>(o.value("lasRecordLen").toInt());
        d.lasPointFormat = static_cast<uint32_t>(o.value("lasPointFormat").toInt());
        d.hasSourceIndex = o.value("hasSourceIndex").toBool() && hasSourceIndex();
        d.hasCrs         = o.value("hasCrs").toBool();
        const QJsonValue count = o.value("pointCount");
        const double countValue = count.toDouble();
        d.hasPointCount = count.isDouble() && std::isfinite(countValue)
                       && countValue >= 0.0 && countValue < std::ldexp(1.0, 64)
                       && std::floor(countValue) == countValue;
        if (d.hasPointCount) d.pointCount = static_cast<uint64_t>(countValue);
        const QJsonArray og = o.value("ownOrigin").toArray();
        const QJsonArray mn = o.value("bboxMin").toArray();
        const QJsonArray mx = o.value("bboxMax").toArray();
        d.hasBbox = mn.size() == 3 && mx.size() == 3;
        for (int k = 0; k < 3; ++k) {
            d.ownOrigin[k] = og.at(k).toDouble();
            d.bboxMin[k]   = mn.at(k).toDouble();
            d.bboxMax[k]   = mx.at(k).toDouble();
            d.hasBbox = d.hasBbox && mn.at(k).isDouble() && mx.at(k).isDouble()
                     && std::isfinite(d.bboxMin[k]) && std::isfinite(d.bboxMax[k])
                     && d.bboxMin[k] <= d.bboxMax[k];
        }
        // A source record that would not fit the reserved space, or a schema
        // this build does not know, would make every decoder read past it.
        const bool known = d.schema == OocAttrSchema::None
                        || d.schema == OocAttrSchema::RawLas
                        || d.schema == OocAttrSchema::CanonicalE57;
        const uint32_t expectStride = kOocMultiRecordHeader + ((d.attrStride + 7u) & ~7u)
                                    + (hasSourceIndex() ? 8u : 0u);
        if (!known || d.attrStride > recordBytes || d.recordStride != expectStride
            || (d.schema == OocAttrSchema::RawLas && d.lasRecordLen != d.attrStride)) {
            qWarning() << path_ << "source" << i << "declares an unusable record layout"
                       << "— per-source attributes will not be available";
            return;
        }
        out.push_back(std::move(d));
    }
    sources_ = std::move(out);
    qInfo() << "Multi-source file:" << sources_.size() << "source(s)";
}

QString OocCloud::crsWkt() const
{
    // flags 0: the file-wide CRS. A multi-source file also stores one WKT per
    // source (flagged with its id), which must not be mistaken for it.
    return QString::fromUtf8(blob(OocBlobTag::Wkt, 0));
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

#ifndef _WIN32
    if (readMode_ == ReadMode::Pread && readFd_ >= 0) {
        char* dst = reinterpret_cast<char*>(out.data());
        size_t done = 0;
        while (done < bytes) {
            const ssize_t r = ::pread(readFd_, dst + done, bytes - done,
                                      static_cast<off_t>(nd.dataOffset + done));
            if (r <= 0) { ok = false; break; }
            done += static_cast<size_t>(r);
        }
    } else
#endif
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
            case OocAttrSchema::Multi: {
                QStringList fmts;
                for (const auto& d : sources_)
                    fmts << (d.format == OocSourceFormat::E57 ? "E57" : "LAS");
                // Records vary by source: report the file's real average.
                attrs = QString("%1 merged sources [%2], %3 B/pt on average")
                            .arg(sources_.size()).arg(fmts.join(' '))
                            .arg(hdr_.totalPoints ? double(hdr_.attrBytesTotal) / double(hdr_.totalPoints) : 0.0,
                                 0, 'f', 1);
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
    if (!mappedFile_ || readMode_ == ReadMode::Pread) return nullptr;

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
