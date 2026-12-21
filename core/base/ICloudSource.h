#pragma once
#include <QString>
#include <vector>
#include <cstdint>
#include <cstddef>
#include <atomic>
#include <memory>
#include <algorithm>
#include <thread>

// ─────────────────────────────────────────────────────────────────────────────
//  ICloudSource — backend-independent view of a hierarchical point cloud
// ─────────────────────────────────────────────────────────────────────────────
//
//   The viewer never talks to a file format. It talks to an octree of nodes,
//   each of which can hand back a flat array of Point3f on demand. Everything
//   above this interface (LodManager, the selectors, NeighborSearch, the AI
//   classifier) only needs:
//
//     • topology  — node bboxes, children, parents, point counts
//     • payload   — "give me the points of node i"
//
//   Four backends implement it:
//
//     OocCloud     the native OOC1 format. Points are stored pre-decoded as
//                  16-byte Point3f records, so a node payload is a memcpy out
//                  of the memory map (or, via nodeDataView(), no copy at
//                  all). Fastest possible access; costs a conversion pass at
//                  import and a second copy of the data on disk.
//
//     CopcCloud    a standard COPC (Cloud Optimized Point Cloud, LAZ 1.4)
//                  file read in place. The octree already exists in the
//                  file's hierarchy EVLR, so there is no import step at all;
//                  the price is that every node payload must be
//                  entropy-decoded before it can be drawn, and no zero-copy
//                  view is possible.
//
//     Potree2Cloud a Potree 2.0 dataset (metadata.json + octree.bin +
//                  hierarchy.bin) read in place, no import step. Payloads are
//                  uncompressed flat records, so decoding is a cheap
//                  attribute-offset copy rather than entropy decoding — but
//                  still not zero-copy, since the on-disk record layout
//                  never matches Point3f.
//
//     Potree1Cloud a legacy Potree 1.x dataset (cloud.js + one .bin file per
//                  octree node) read in place. Same cheap-decode profile as
//                  Potree2Cloud, but every node is its own small file instead
//                  of one shared blob — the trade-off this backend exists to
//                  quantify against Potree2Cloud and COPC.
//
//   The point of having all four is measurement: identical traversal,
//   identical consumers, so the difference between them is exactly the cost
//   of the storage strategy. See CloudMetrics and CloudBenchmark.h.
//
//   Topology storage lives HERE rather than behind virtuals: node() and
//   parentOf() are called millions of times per frame by the LOD selection
//   loop, and a vtable hop per call is a measurable tax for no benefit — the
//   node array has the same shape whatever the file format. Only payload
//   access, which differs fundamentally between backends, is virtual.

// ── Point layout: 16 bytes (3×float + 3×uint8 + 1 pad) ─────────────────────
//   `pad` is 0, except in a multi-source OOC1 file (OocHeader::sourceCount
//   != 0), where it holds the id of the source file the point came from.
struct Point3f {
    float   x, y, z;
    uint8_t r, g, b, pad;
};
static_assert(sizeof(Point3f) == 16);

// ── Octree node descriptor (80 bytes, lives in-memory after load) ────────────
//   Each point belongs to EXACTLY ONE node (no duplicates).
//   Internal nodes hold a coarse subsample; leaves hold all remaining points.
//   This is the OOC1 on-disk layout, and also the in-memory shape a COPC
//   hierarchy is translated into at load time.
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

// ── CloudMetrics ────────────────────────────────────────────────────────────
//   Per-source I/O and decode accounting, updated by every payload access.
//   Cheap enough to leave permanently enabled (a handful of relaxed atomic
//   adds per node load, against tens of microseconds of actual work).
//
//   The interesting derived quantities for comparing backends:
//     storageBytesRead / pointsDelivered   → bytes of file traffic per point
//     pointBytesDelivered / storageBytesRead → expansion factor of the format
//     pointsDelivered / (ioNanos+decodeNanos) → effective point throughput
struct CloudMetrics {
    std::atomic<uint64_t> nodeLoads{0};            // loadNodeData() calls that did work
    std::atomic<uint64_t> viewHits{0};             // nodeDataView() zero-copy accesses
    std::atomic<uint64_t> pointsDelivered{0};      // points handed to callers
    std::atomic<uint64_t> storageBytesRead{0};     // bytes pulled from the file
                                                   // (compressed bytes for COPC)
    std::atomic<uint64_t> pointBytesDelivered{0};  // pointsDelivered × sizeof(Point3f)
    std::atomic<uint64_t> ioNanos{0};              // time fetching bytes from storage
    std::atomic<uint64_t> decodeNanos{0};          // time turning them into Point3f

    // Plain-old-data copy, safe to pass around and format.
    struct Snapshot {
        uint64_t nodeLoads           = 0;
        uint64_t viewHits            = 0;
        uint64_t pointsDelivered     = 0;
        uint64_t storageBytesRead    = 0;
        uint64_t pointBytesDelivered = 0;
        uint64_t ioNanos             = 0;
        uint64_t decodeNanos         = 0;
    };

    Snapshot snapshot() const {
        Snapshot s;
        s.nodeLoads           = nodeLoads.load(std::memory_order_relaxed);
        s.viewHits            = viewHits.load(std::memory_order_relaxed);
        s.pointsDelivered     = pointsDelivered.load(std::memory_order_relaxed);
        s.storageBytesRead    = storageBytesRead.load(std::memory_order_relaxed);
        s.pointBytesDelivered = pointBytesDelivered.load(std::memory_order_relaxed);
        s.ioNanos             = ioNanos.load(std::memory_order_relaxed);
        s.decodeNanos         = decodeNanos.load(std::memory_order_relaxed);
        return s;
    }

    void reset() {
        nodeLoads.store(0, std::memory_order_relaxed);
        viewHits.store(0, std::memory_order_relaxed);
        pointsDelivered.store(0, std::memory_order_relaxed);
        storageBytesRead.store(0, std::memory_order_relaxed);
        pointBytesDelivered.store(0, std::memory_order_relaxed);
        ioNanos.store(0, std::memory_order_relaxed);
        decodeNanos.store(0, std::memory_order_relaxed);
    }
};

// ── ICloudSource ────────────────────────────────────────────────────────────
class ICloudSource {
public:
    virtual ~ICloudSource() = default;

    ICloudSource()                               = default;
    ICloudSource(const ICloudSource&)            = delete;
    ICloudSource& operator=(const ICloudSource&) = delete;

    // ── Topology: non-virtual, shared storage, hot path ──────────────────────
    int             nodeCount()        const { return static_cast<int>(nodes_.size()); }
    const NodeDesc& node(int i)        const { return nodes_[i]; }
    int             parentOf(int i)    const { return parentOf_[i]; }   // -1 for root
    uint32_t        nodeDataCount(int i) const { return nodes_[i].pointCount; }

    // ── Extent / size: virtual, called a handful of times per session ────────
    virtual const float* globalBmin()  const = 0;
    virtual const float* globalBmax()  const = 0;
    virtual uint64_t     totalPoints() const = 0;
    // World coordinates are local coordinates plus this origin.
    virtual const double* origin() const {
        static const double zero[3] = {0.0, 0.0, 0.0};
        return zero;
    }

    // ── Payload access ───────────────────────────────────────────────────────
    //   Must be safe to call concurrently from any number of threads.
    virtual bool loadNodeData(int nodeIdx, std::vector<Point3f>& out) const = 0;

    // Zero-copy pointer to a node's points, valid for the lifetime of this
    // object. nullptr when the backend cannot expose points directly — a
    // compressed format always has to decode into a caller-owned buffer, so
    // every caller must be prepared to fall back to loadNodeData().
    virtual const Point3f* nodeDataView(int /*nodeIdx*/) const { return nullptr; }

    // True iff nodeDataView() can return a pointer.
    virtual bool isMapped() const { return false; }

    // ── Access-pattern hint ──────────────────────────────────────────────────
    //   Selects between sequential and random access advice for backends that
    //   serve points from a memory mapping. Sequential is the default that
    //   OocCloud sets at open time; this exists so the benchmark can force the
    //   other policy and measure the difference. Backends that do not mmap, or
    //   that read explicitly, ignore it.
    virtual void adviseSequentialScan(bool /*on*/) const {}

    // ── Read-ahead ───────────────────────────────────────────────────────────
    //   Starts fetching a node's bytes in the background and returns at once.
    //   A page fault on a mapping is one synchronous read, so N loader threads
    //   keep only N reads in flight; this lets the disk see the whole queue.
    //   Cold 486M-point OOC1 traversal: 382 MB/s with 1 reader, 1171 MB/s with
    //   16. Backends that do not read through a mapping ignore it.
    virtual void prefetchNode(int /*nodeIdx*/) const {}

    // Node loads the viewer keeps in flight (LodManager's enqueue cap). The
    // benchmark prefetches the same window ahead of its readers, so it
    // measures the viewer's I/O regime rather than a shallower one.
    static constexpr int kMaxLoadsInFlight = 1024;

    // How far ahead of the readers node read-ahead is requested. Deliberately
    // much shallower than kMaxLoadsInFlight: hinting a whole 1024-node wave
    // at once made cold reads SLOWER on macOS/APFS — the file system then
    // reads far ahead of the consumers, in an order they do not follow, and
    // on a file larger than RAM the early pages are evicted before use. Cold
    // OOC1 traversals (F_RDADVISE read-ahead, 32 readers), window 1024 → 128:
    // 2e7-point budget 179-184 → 200-202 Mpts/s on a 399M-point cloud,
    // 186 → 207 on an 864M-point one; whole-file pass of the latter
    // 56-72 → 205. 32-256 measured alike; 4096 fell to 36.
    static constexpr int kReadAheadDepth = 128;

    // Reader concurrency for I/O/page-fault-bound work: node loads (a page
    // fault blocks its thread without consuming CPU, so more readers than
    // physical cores keep more faults in flight instead of fighting over
    // compute) and the benchmark's own traversal, which walks the same
    // access pattern. Deliberately oversubscribes: CloudBenchmark.cpp's
    // --threads sweep (cold cache, whole-file traversal) on OOC1 files from
    // 46 MB to 54 GB found wall-clock still improving at 4x the core count,
    // flattening out only past that — well above what the OLD default
    // (QThreadPool::globalInstance()'s core-count sizing) gave either the
    // viewer or the benchmark. Not used for CPU-bound work (density/noise
    // estimation, RANSAC, KNN search, KPConv inference), which stays on
    // QThreadPool::globalInstance() sized by the OS at the physical core
    // count — oversubscribing genuine compute would cost cache thrashing and
    // context-switch overhead the benchmark never measured. Shared by
    // LodManager (its dedicated node-load pool, see LodManager::LodManager)
    // and CloudBenchmark (its default --threads) so the two stay in sync
    // instead of drifting apart as two copies of the same magic number.
    static int ioThreadCount() {
        const int cores = static_cast<int>(std::thread::hardware_concurrency());
        return std::clamp((cores > 0 ? cores : 4) * 4, 16, 64);
    }

    // ── Identification / reporting ───────────────────────────────────────────
    virtual const char* backendName() const = 0;   // "OOC1", "COPC"
    const QString&      sourcePath()  const { return path_; }

    // Size of the backing file in bytes (0 if unknown). Reported alongside the
    // metrics so on-disk footprint can be compared per point.
    virtual uint64_t storageBytes() const { return 0; }

    // One-line human-readable summary of format specifics (point format,
    // compression, spacing…). Shown in the metrics panel.
    virtual QString formatDetails() const { return {}; }

    CloudMetrics& metrics() const { return metrics_; }

protected:
    std::vector<NodeDesc> nodes_;
    std::vector<int32_t>  parentOf_;   // parentOf_[child] = parent, -1 for root
    QString               path_;

    // Fills parentOf_ from the childIdx links in nodes_. O(N).
    void buildParentMap() {
        parentOf_.assign(nodes_.size(), -1);
        for (size_t i = 0; i < nodes_.size(); ++i)
            for (int c = 0; c < 8; ++c)
                if (nodes_[i].childIdx[c] >= 0)
                    parentOf_[static_cast<size_t>(nodes_[i].childIdx[c])] =
                        static_cast<int32_t>(i);
    }

    mutable CloudMetrics metrics_;
};

// ── openCloudSource ─────────────────────────────────────────────────────────
//   Backend selection by content sniffing, falling back to the extension:
//   .ooc → OocCloud, a file carrying a COPC info VLR → CopcCloud,
//   metadata.json of a Potree 2.0 dataset → Potree2Cloud, cloud.js of a
//   Potree 1.x dataset → Potree1Cloud. Returns nullptr and fills `error` if
//   the file matches none of these. (Defined in CloudSourceFactory.cpp.)
std::unique_ptr<ICloudSource> openCloudSource(const QString& path,
                                              QString* error = nullptr);

// True if openCloudSource() can be expected to succeed on this path, i.e. the
// file is directly viewable with no import/conversion step.
bool isDirectlyViewable(const QString& path);
