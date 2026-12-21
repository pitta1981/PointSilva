#pragma once
#include "ICloudSource.h"
#include <QString>
#include <cstdint>

// ─────────────────────────────────────────────────────────────────────────────
//  CloudBenchmark — same workload, N storage strategies
// ─────────────────────────────────────────────────────────────────────────────
//
//   Runs the viewer's actual access pattern against any ICloudSource and
//   reports what it cost. Because every backend exposes identical topology
//   and an identical payload call, the only variable is how the points are
//   stored, which is what makes the numbers a fair comparison rather than
//   unrelated measurements:
//
//     open        parse the index (OOC1 header + node table / COPC hierarchy
//                 EVLR). Does not touch point data.
//     firstFrame  materialise the coarsest nodes up to a small point budget —
//                 what the viewer must have on screen before it can show
//                 anything, i.e. the startup latency the user feels. Budgeted
//                 by POINTS, not by level: the two backends build differently
//                 shaped octrees, so "levels 0..2" would mean a different
//                 amount of work in each and compare nothing.
//
//                 Reported TWICE, because one number cannot describe it:
//
//                   firstFrameMs      cold — the first touch of the file in
//                                     this process, pages not yet resident.
//                   firstFrameWarmMs  warm — the same descent repeated with
//                                     the pages now in the OS page cache,
//                                     best of firstFrameWarmRepeats.
//
//                 Measuring only the cold sample was actively misleading, and
//                 the gap is not a detail: on one 20 M-point file OOC1 reads
//                 ~70 ms cold but ~4 ms warm — from slowest of the four
//                 backends to fastest. The cold figure is dominated by page
//                 faults, not by format: OOC1 serves points by memcpy from an
//                 mmap with no readahead hint, so a cold page is a synchronous
//                 fault served a page at a time, while the Potree backends
//                 issue explicit reads the kernel satisfies with readahead in
//                 one large I/O. Warm, with that term gone, OOC1's lack of a
//                 decode stage is what shows.
//
//                 Neither number alone is "the" answer. Cold models a viewer
//                 opening a file nobody has touched; warm models the format's
//                 own cost with I/O out of the way — and only the second is
//                 stable enough to compare across backends, since the first
//                 measures whatever the page cache happened to be holding
//                 (measured as bimodal: ~4 ms or ~70 ms on the same file, with
//                 no values in between, flipping purely on cache residency).
//
//                 Both are fixed by firstFramePoints (below), NOT by
//                 BenchOptions::pointBudget — sweeping --budget in a loop over
//                 the same file will not move them, by design: they model a
//                 constant "coarse preload" cost the viewer pays regardless of
//                 how much the user later scrolls in. To force a genuinely
//                 cold cold-sample, drop the OS cache between runs (e.g.
//                 `sudo purge` on macOS) or use a fresh copy of the file.
//     traverse    breadth-first descent loading node payloads until the point
//                 budget is spent, mirroring how LodManager refines the octree.
//                 Best of `repeats`, so it reports warm-cache steady state.
//
//   firstFrame and traverse are therefore NOT directly comparable to each other
//   within one backend — one is cold, the other warm. Compare each across
//   backends instead; that is the axis this tool exists to measure.
//
//   Note on what is NOT measured here: the import step. OOC1 requires a full
//   read + octree build before this benchmark can start at all, whereas COPC
//   starts from the file as delivered. That asymmetry is the other half of the
//   trade-off, and it is reported separately by the caller (import wall time is
//   already shown by the progress dialog at conversion time).
struct BenchOptions {
    int64_t pointBudget     = 20'000'000;  // stop the traversal after this many points
    int     repeats         = 1;           // repeat the traversal; the best run wins
    int     threads         = 0;           // concurrent node loaders; 0 = the viewer's pool size
    int64_t firstFramePoints = 1'000'000;  // point budget of the "first frame" pass
    int     firstFrameWarmRepeats = 3;     // warm first-frame samples; the best wins
    // Readers resolving the first-frame nodes. 0 = the same as the traversal
    // (the viewer's pool size): LodManager::preloadTopLevels resolves them on
    // the node-load pool, in parallel. 1 reproduces the serial first frame
    // every result before this option was measured with.
    int     firstFrameThreads = 0;

    // Node visit order for the traversal pass. BFS is what LodManager's
    // refinement actually produces and is the default. FileOrder models the
    // one whole-file sweep that exists outside rendering — CloudWriter's
    // export walks nodes 0..N-1 — and is the order in which a readahead hint
    // can plausibly help, so the two are worth measuring separately rather
    // than assuming a single "full traversal" number covers both.
    //
    // Priority replays LodManager::selectCut's actual octree-cut algorithm
    // (same hunger-ordered priority queue, same frustum culling, same
    // geometric-mean coverage-stop, same availCap/node-cap guard rails —
    // ported to a free function in CloudBenchmark.cpp since selectCut() is a
    // private LodManager member tied to a live vtkRenderer) against a
    // synthetic, deterministic camera (see makeSyntheticView in
    // CloudBenchmark.cpp): centred on the cloud's bounding box, far enough
    // back to frame the whole extent, fixed FOV/viewport. It exists to
    // measure whether BFS is actually a reasonable stand-in for the viewer's
    // real access pattern — see BenchResult::bfsCompareNodes/Points for the
    // divergence at the same point budget.
    enum class Order { Bfs, FileOrder, Priority };
    Order order = Order::Bfs;

    // Target on-screen spacing (px) used only by Order::Priority — same knob
    // and same default as LodManager::targetSpacingPx_.
    float prioritySpacingPx = 2.0f;

    // Level cap for the "level-capped" first-frame pass (point 2): replays
    // LodManager::preloadTopLevels(N) exactly — BFS by LEVEL, not by point
    // budget. Always measured alongside the existing points-budget first
    // frame (firstFramePoints), not instead of it: they answer different
    // questions (backend comparison vs real OOC1 preload latency).
    int firstFrameMaxLevel = 2;

    // Force the mapping back to MADV_RANDOM for the traversal, undoing the
    // MADV_SEQUENTIAL default OocCloud sets at open time. Exists so the two
    // policies can be measured against each other rather than asserted; see
    // the comment in OocCloud::mapFile for what the difference costs.
    bool madviseRandom = false;

    // Read-ahead as the viewer issues it (ICloudSource::prefetchNode): the
    // traversal keeps kMaxLoadsInFlight nodes requested ahead of its readers,
    // the first frame requests all of its nodes up front. Off only to measure
    // what it is worth.
    bool prefetch = true;

    // Prefetch granularity for the TRAVERSAL pass only (point 4). PerNode
    // issues one MADV_WILLNEED per node exactly as ICloudSource::prefetchNode
    // does (which OocCloud::prefetchNode and LodManager::enqueueLoad share in
    // production). Sector instead groups the upcoming prefetch window's node
    // byte ranges (NodeDesc::dataOffset/pointCount) into contiguous blocks of
    // ~sectorBlockBytes and issues one madvise call per block. Implemented as
    // a path local to CloudBenchmark.cpp — OocCloud::prefetchNode itself is
    // untouched, so production behaviour cannot change. Silently falls back
    // to PerNode on a backend that isn't memory-mapped (isMapped() == false),
    // since there is no address range to merge.
    enum class Prefetch { PerNode, Sector };
    Prefetch prefetchMode     = Prefetch::PerNode;
    int64_t  sectorBlockBytes = 8 * 1024 * 1024;   // 8 MB; suggested range 4-16 MB
};

struct BenchResult {
    QString  backend;
    QString  path;
    QString  details;                  // ICloudSource::formatDetails()

    // ── Static properties ────────────────────────────────────────────────────
    uint64_t totalPoints    = 0;
    uint64_t nodeCount      = 0;
    uint64_t storageBytes   = 0;       // size of the file on disk
    int      maxLevel       = 0;
    bool     zeroCopyCapable = false;  // nodeDataView() can serve points

    // ── Access regime actually used ──────────────────────────────────────────
    int      threads  = 0;             // traversal readers
    int      firstFrameThreads = 0;    // first-frame readers
    bool     prefetch = false;         // read-ahead on (see BenchOptions)

    // ── Timings (milliseconds, wall clock) ───────────────────────────────────
    double   openMs           = 0.0;
    double   firstFrameMs     = 0.0;   // cold: first touch, pages not resident
    double   firstFrameWarmMs = 0.0;   // warm: best of firstFrameWarmRepeats
    double   traverseMs       = 0.0;   // best of `repeats`

    // ── Level-capped first frame (point 2) ───────────────────────────────────
    //   Replays LodManager::preloadTopLevels(firstFrameMaxLevel) exactly:
    //   BFS truncated by LEVEL, not by point budget. Measured unconditionally,
    //   alongside firstFrameMs/firstFrameWarmMs above rather than instead of
    //   them — the two are different questions (see BenchOptions::Order for
    //   why levels and points aren't interchangeable across backends).
    double   firstFrameLevelMs      = 0.0;   // cold
    double   firstFrameLevelWarmMs  = 0.0;   // warm, best of firstFrameWarmRepeats
    uint64_t firstFrameLevelNodes   = 0;
    uint64_t firstFrameLevelPoints  = 0;

    // ── Traversal accounting (one repeat) ────────────────────────────────────
    uint64_t nodesVisited        = 0;
    uint64_t pointsRead          = 0;
    uint64_t storageBytesRead    = 0;  // file traffic (compressed, for COPC)
    uint64_t pointBytesDelivered = 0;  // pointsRead × 16
    double   ioMs                = 0.0;
    double   decodeMs            = 0.0;
    double   traverseCpuMs       = 0.0;  // Σ per-thread CPU time (point 3); 0 on
                                         // a platform with no thread-CPU-time API
    uint64_t prefetchCalls       = 0;    // madvise/prefetchNode calls issued (point 4)

    // ── Order::Priority diagnostics (point 1; zero for Bfs/FileOrder) ────────
    //   How far the priority-order cut diverges from a plain BFS at the SAME
    //   point budget: bfsCompareNodes/Points are what bfsOrder() would have
    //   selected under opt.pointBudget, for direct comparison against
    //   nodesVisited/pointsRead above (which, when order==Priority, describe
    //   what selectCut's cut actually contains).
    QString  order;                     // "bfs" | "file" | "priority", for CSV grouping
    uint64_t bfsCompareNodes  = 0;
    uint64_t bfsComparePoints = 0;

    // ── Derived (filled by runCloudBenchmark) ────────────────────────────────
    double   diskBytesPerPoint    = 0.0;   // storageBytes / totalPoints
    double   trafficBytesPerPoint = 0.0;   // storageBytesRead / pointsRead
    double   expansionFactor      = 0.0;   // delivered / read
    double   throughputMptsPerSec = 0.0;   // pointsRead / traverseMs

    // ── Decoded-data fingerprint ─────────────────────────────────────────────
    //   Proof that the two backends actually produced the same cloud, without
    //   which every timing above would be comparing different work.
    //
    //   Only origin-INDEPENDENT quantities are usable here: each backend shifts
    //   world coordinates by its own file's bbox centre, and two files built
    //   from one source can disagree on that centre by a rounding step. Extent
    //   (max − min per axis) and mean colour cancel that shift out; a raw
    //   coordinate sum would not, and would flag a false mismatch.
    //   Only `extent` survives a truncated traversal. When the point budget
    //   cuts the descent short, the two backends stop on DIFFERENT subsets —
    //   their octrees have different shapes, so "the first 20 M points in BFS
    //   order" is not the same 20 M points in each. Point count and mean colour
    //   are then sampling artefacts and must not be compared; extent still can
    //   be, because both cover the whole model from the coarse levels down.
    double   extent[3]  = {0, 0, 0};    // bbox size of all decoded points
    double   meanRgb[3] = {0, 0, 0};    // mean colour, validates the colour path
    double   checksum   = 0.0;          // Σ(x+y+z), origin-dependent: compare
                                        // across runs of ONE backend only
    bool     completeTraversal = false; // the budget covered the whole cloud
};

// Opens `path` with the appropriate backend and benchmarks it.
// Returns false and fills `error` if the file cannot be opened.
bool runCloudBenchmark(const QString& path, const BenchOptions& opt,
                       BenchResult& out, QString* error = nullptr);

// Benchmarks an already-open source (used by the in-app metrics panel, which
// must not reopen the file the viewer is using).
void runCloudBenchmark(ICloudSource& src, const BenchOptions& opt,
                       BenchResult& out);

// Human-readable multi-line report.
QString formatBenchReport(const BenchResult& r);

// Side-by-side comparison of two runs, OOC1 first by convention.
QString formatBenchComparison(const BenchResult& a, const BenchResult& b);

// Machine-readable single row + its header, for collecting series of runs.
QString benchCsvHeader();
QString benchCsvRow(const BenchResult& r);
