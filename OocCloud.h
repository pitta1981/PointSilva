#pragma once
#include <QString>
#include <vector>
#include <functional>
#include <cstdint>
#include <cstddef>
#include <fstream>
#include <atomic>

// ── Point layout: 16 bytes (3×float + 3×uint8 + 1 pad) ─────────────────────
struct Point3f {
    float   x, y, z;
    uint8_t r, g, b, pad;
};
static_assert(sizeof(Point3f) == 16);

// ── Octree node descriptor (80 bytes, lives in-memory after load) ────────────
//   Each point belongs to EXACTLY ONE node (no duplicates).
//   Internal nodes hold a coarse subsample; leaves hold all remaining points.
struct NodeDesc {
    uint64_t dataOffset;    // absolute byte offset of this node's points in file
    uint32_t pointCount;    // number of points owned by this node
    uint8_t  childMask;     // bit i set  → child i exists
    uint8_t  pad[3];
    int32_t  childIdx[8];   // global node index, -1 if absent
    float    bmin[3];       // AABB min (local coords)
    float    bmax[3];       // AABB max
    int32_t  level;
    int32_t  selfIdx;
};
static_assert(sizeof(NodeDesc) == 80);

// ── File header ──────────────────────────────────────────────────────────────
static constexpr uint32_t OOC_MAGIC   = 0x434F4F31; // 'OOC1'
static constexpr uint32_t OOC_VERSION = 1;
static constexpr int      INTERNAL_MAX = 8000;   // points kept at each internal node
static constexpr int      LEAF_MAX     = 50000;  // max points in a leaf
static constexpr int      MAX_LEVEL    = 10;     // safety depth cap

struct OocHeader {
    uint32_t magic;
    uint32_t version;
    uint64_t totalPoints;
    float    globalBmin[3];
    float    globalBmax[3];
    uint32_t nodeCount;
    uint32_t pad;
    // Followed by nodeCount × NodeDesc, then 64-byte-aligned point data
};

// ── Main class ───────────────────────────────────────────────────────────────
class OocCloud {
public:
    OocCloud() = default;
    ~OocCloud();

    // Non-copyable (holds mmap handle)
    OocCloud(const OocCloud&)            = delete;
    OocCloud& operator=(const OocCloud&) = delete;

    // Build an OOC file from an in-memory point array (suitable for ≤~100M pts).
    // pts is consumed (moved/sorted internally).
    bool build(const QString& outPath, std::vector<Point3f> pts);

    // Streaming build for files too large to fit in RAM.
    // readerFn streams all points through a BatchCb; it is called exactly once.
    // bmin/bmax must be the world-space bounding box of the streamed coordinates
    // (use CloudReader::peekBbox to obtain them cheaply from file headers).
    // Points are binned into 8 temporary sector files on the same filesystem as
    // outPath, each sector is then built in-memory, and the sectors are merged.
    using BatchCb = std::function<void(std::vector<Point3f>&&, int64_t)>;
    bool buildStreaming(const QString& outPath,
                        const float bmin[3], const float bmax[3],
                        std::function<bool(BatchCb, QString*)> readerFn,
                        QString* error = nullptr);

    // Load only the node metadata (cheap, called at startup).
    bool load(const QString& path);

    // Thread-safe: uses mmap if available, else opens its own file handle.
    bool loadNodeData(int nodeIdx, std::vector<Point3f>& out) const;

    // Zero-copy: direct pointer into the memory-mapped file.
    // Valid for the lifetime of this OocCloud. nullptr if not mmap'd.
    const Point3f* nodeDataView(int nodeIdx) const;
    uint32_t       nodeDataCount(int nodeIdx) const { return nodes_[nodeIdx].pointCount; }
    bool           isMapped()               const { return mappedFile_ != nullptr; }

    // Parent index of a node (-1 for root). Built at load() time in O(N).
    int  parentOf(int nodeIdx) const { return parentOf_[nodeIdx]; }

    int          nodeCount()   const { return static_cast<int>(nodes_.size()); }
    const NodeDesc& node(int i) const { return nodes_[i]; }
    const float* globalBmin()  const { return hdr_.globalBmin; }
    const float* globalBmax()  const { return hdr_.globalBmax; }
    uint64_t     totalPoints() const { return hdr_.totalPoints; }

private:
    // Recursive builder: writes node data to the output file immediately, frees
    // RAM. Safe to call concurrently on disjoint subtrees. Returns false on
    // I/O error.
    bool buildNode(std::vector<Point3f>& pts,
                   const float bmin[3], const float bmax[3],
                   int level, int selfIdx);

    QString                path_;
    OocHeader              hdr_{};
    std::vector<NodeDesc>  nodes_;

    // ── Build-time output state (valid only during build()/buildStreaming()) ──
    // The payload is written through a raw positional handle rather than a
    // std::ofstream: many builder threads emit node payloads at once, and
    // pwrite / WriteFile-with-offset let each target a disjoint byte range
    // without sharing a seek cursor. An ofstream would force a mutex held
    // across the write itself, which serializes the whole build.
#ifdef _WIN32
    void* outHandle_ = nullptr;   // HANDLE; nullptr when closed
#else
    int   outFd_     = -1;
#endif
    bool openOutput(const QString& path, uint64_t reserveBytes, QString* error);
    void closeOutput();
    bool writeAt(uint64_t offset, const void* data, size_t bytes) const;

    // Bump allocator for output byte ranges: a thread claims its slice with one
    // fetch_add, then writes outside any lock.
    std::atomic<uint64_t> buildWriteOffset_{0};

    // Bump allocator for node indices. nodes_ is pre-sized to the upper bound
    // before the parallel phase starts, so handing out an index needs no lock
    // and no reallocation can invalidate a concurrently held reference.
    // Returns -1 (and latches buildFailed_) if the bound was exceeded.
    std::atomic<uint32_t> nodeCursor_{0};
    std::atomic<bool>     buildFailed_{false};
    int newNode(int level, const float bmin[3], const float bmax[3]);

    // Memory-mapped file handle (set by load(), released by destructor/next load).
    void*  mappedFile_ = nullptr;
    size_t mappedSize_ = 0;
#ifdef _WIN32
    void*  mapObject_  = nullptr; // HANDLE to the Windows file-mapping object
#endif

    void unmapFile();
    bool mapFile(const QString& path);

    // Parent index per node (-1 for root). Built in O(N) during load().
    std::vector<int32_t> parentOf_;
};
