#include <cstdlib>
#include "CloudBenchmark.h"
#include "FileMapping.h"

#include <QFileInfo>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <deque>
#include <queue>
#include <unordered_map>

#include <thread>
#include <vector>

#include <vtkCamera.h>
#include <vtkMath.h>
#include <vtkMatrix4x4.h>
#include <vtkSmartPointer.h>

#if !defined(_WIN32)
#include <time.h>
#endif

namespace {

using Clock = std::chrono::steady_clock;

double msSince(Clock::time_point t0)
{
    return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

// Breadth-first node order, truncated at `pointBudget` points.
//
// BFS is not an arbitrary choice: it is the order LodManager's refinement
// actually produces, coarse levels first and finer ones only where the budget
// allows. Reading nodes in file order instead would flatter whichever backend
// happens to have laid them out sequentially, which is exactly the artefact
// this benchmark exists to avoid.
std::vector<int> bfsOrder(const ICloudSource& src, int64_t pointBudget)
{
    std::vector<int> order;
    if (src.nodeCount() == 0) return order;

    std::deque<int> q{0};
    int64_t budget = pointBudget;
    while (!q.empty() && budget > 0) {
        const int idx = q.front();
        q.pop_front();
        order.push_back(idx);
        budget -= static_cast<int64_t>(src.nodeDataCount(idx));

        const NodeDesc& nd = src.node(idx);
        for (int c = 0; c < 8; ++c)
            if (nd.childIdx[c] >= 0) q.push_back(nd.childIdx[c]);
    }
    return order;
}

// Node order as laid out in the file, truncated at `pointBudget` points.
//
// This is the order CloudWriter's export sweep visits nodes in, and the only
// order in this codebase that is linear in the file: every query path picks
// its nodes by AABB test and visits whatever survives, in no particular
// layout order.
//
// Kept next to bfsOrder() because the pair was the experiment behind the
// MADV_SEQUENTIAL default in OocCloud::mapFile — and it came out the opposite
// way round from the obvious guess. Sequential advice bought 1.6-1.8x in BFS
// order and nothing measurable here, which is why the win is attributed to
// clustering the faults inside each node's contiguous block rather than to
// readahead across nodes. Note this reads the point payload, not the
// attribute region the export actually walks, so it is not a faithful model
// of export cost.
std::vector<int> fileOrder(const ICloudSource& src, int64_t pointBudget)
{
    std::vector<int> order;
    int64_t budget = pointBudget;
    for (int i = 0; i < src.nodeCount() && budget > 0; ++i) {
        order.push_back(i);
        budget -= static_cast<int64_t>(src.nodeDataCount(i));
    }
    return order;
}

// Node order truncated by LEVEL (BFS by level, 0..maxLevel), not by point
// budget. Ported from LodManager::preloadTopLevels() — see BenchOptions::
// firstFrameMaxLevel — so the "level-capped" first-frame pass measures
// exactly what preloadTopLevels(2) costs in production, as opposed to the
// point-budget first frame above (bfsOrder truncated at firstFramePoints),
// which exists to compare backends whose octrees have different shapes.
std::vector<int> levelOrder(const ICloudSource& src, int maxLevel)
{
    std::vector<int> order;
    if (src.nodeCount() == 0) return order;

    std::vector<int> frontier = {0};
    std::vector<int> next;
    for (int lv = 0; lv <= maxLevel && !frontier.empty(); ++lv) {
        next.clear();
        for (int idx : frontier) {
            order.push_back(idx);
            const NodeDesc& nd = src.node(idx);
            for (int c = 0; c < 8; ++c)
                if (nd.childIdx[c] >= 0) next.push_back(nd.childIdx[c]);
        }
        frontier = std::move(next);
    }
    return order;
}

// ── Priority-order traversal (mirrors LodManager::selectCut) ───────────────
//
//   Ported near-verbatim from LodManager.cpp (selectCut/projectedScreenAreaPx/
//   projectedDiamPx/inFrustum) as free functions: the originals are private
//   LodManager members that read cloud_/renderer_ state tied to a live
//   vtkRenderer, and this benchmark is deliberately headless. Kept as a
//   faithful port rather than a re-derivation so Order::Priority measures the
//   ACTUAL octree cut the viewer produces (same hunger-ordered priority
//   queue, same 1% frustum-culling margin, same geometric-mean coverage-stop,
//   same availCap/node-cap guard rails) against a synthetic, reproducible
//   camera instead of the live one — see makeSyntheticView() below.
namespace priority {

struct ViewInfo {
    double camPos[3]   = { 0, 0, 0 };
    double focalPx      = 1.0;
    float  vpW          = 1.f;
    float  vpH          = 1.f;
    double proj[16]     = { 0 };
    bool   projValid    = false;
    double frustum[24]  = { 0 };
};

// Verbatim port of LodManager::projectedDiamPx.
float projectedDiamPx(const float* bmin, const float* bmax,
                      double cx, double cy, double cz, double focalPx)
{
    float dx = bmax[0]-bmin[0], dy = bmax[1]-bmin[1], dz = bmax[2]-bmin[2];
    float r  = std::sqrt(dx*dx + dy*dy + dz*dz) * 0.5f;

    const float px = std::clamp(static_cast<float>(cx), bmin[0], bmax[0]);
    const float py = std::clamp(static_cast<float>(cy), bmin[1], bmax[1]);
    const float pz = std::clamp(static_cast<float>(cz), bmin[2], bmax[2]);
    float d = std::sqrt(static_cast<float>(
        (px-cx)*(px-cx) + (py-cy)*(py-cy) + (pz-cz)*(pz-cz)));

    if (d < 1e-6f) return 1e6f;
    return (r / d) * static_cast<float>(focalPx) * 2.0f;
}

// Verbatim port of LodManager::projectedScreenAreaPx.
float projectedScreenAreaPx(const NodeDesc& n, const ViewInfo& vi, float& distOut)
{
    const float bcx = (n.bmin[0] + n.bmax[0]) * 0.5f;
    const float bcy = (n.bmin[1] + n.bmax[1]) * 0.5f;
    const float bcz = (n.bmin[2] + n.bmax[2]) * 0.5f;

    const float ncx = std::clamp(static_cast<float>(vi.camPos[0]), n.bmin[0], n.bmax[0]);
    const float ncy = std::clamp(static_cast<float>(vi.camPos[1]), n.bmin[1], n.bmax[1]);
    const float ncz = std::clamp(static_cast<float>(vi.camPos[2]), n.bmin[2], n.bmax[2]);
    const double ddx = ncx - vi.camPos[0];
    const double ddy = ncy - vi.camPos[1];
    const double ddz = ncz - vi.camPos[2];
    distOut = static_cast<float>(std::sqrt(ddx*ddx + ddy*ddy + ddz*ddz));

    const float vpArea = vi.vpW * vi.vpH;

    const float diam = projectedDiamPx(n.bmin, n.bmax,
                                       vi.camPos[0], vi.camPos[1], vi.camPos[2],
                                       vi.focalPx);
    if (diam >= 1e6f) return vpArea;

    const float rPx = diam * 0.5f;
    if (!vi.projValid) return std::min(diam * diam, vpArea);

    const double* m = vi.proj;
    const double wclip = m[12]*bcx + m[13]*bcy + m[14]*bcz + m[15];
    if (wclip <= 1e-9) return std::min(diam * diam, vpArea);
    const double xn = (m[0]*bcx + m[1]*bcy + m[2]*bcz + m[3]) / wclip;
    const double yn = (m[4]*bcx + m[5]*bcy + m[6]*bcz + m[7]) / wclip;
    const float  sx = static_cast<float>((xn * 0.5 + 0.5) * vi.vpW);
    const float  sy = static_cast<float>((yn * 0.5 + 0.5) * vi.vpH);

    const float x0 = std::max(0.f,     sx - rPx);
    const float x1 = std::min(vi.vpW,  sx + rPx);
    const float y0 = std::max(0.f,     sy - rPx);
    const float y1 = std::min(vi.vpH,  sy + rPx);
    const float w  = std::max(0.f, x1 - x0);
    const float h  = std::max(0.f, y1 - y0);
    return std::min(w * h, vpArea);
}

// Verbatim port of LodManager::inFrustum (1% relative margin against
// precision-induced false culling at the frustum boundary).
bool inFrustum(const float* bmin, const float* bmax, const double planes[24])
{
    float dx = bmax[0]-bmin[0], dy = bmax[1]-bmin[1], dz = bmax[2]-bmin[2];
    float e = std::max({dx, dy, dz}) * 0.01f;

    for (int p = 0; p < 6; ++p) {
        const double* pl = planes + p * 4;
        double px = pl[0] > 0 ? double(bmax[0])+e : double(bmin[0])-e;
        double py = pl[1] > 0 ? double(bmax[1])+e : double(bmin[1])-e;
        double pz = pl[2] > 0 ? double(bmax[2])+e : double(bmin[2])-e;
        if (pl[0]*px + pl[1]*py + pl[2]*pz + pl[3] < 0)
            return false;
    }
    return true;
}

// Guard rail on cut size, mirrors LodManager's kMaxCutNodes (same value).
constexpr int kMaxCutNodes = 100'000;

struct CutNode { int idx; float need; float dist; uint32_t avail; };

struct SelectResult {
    std::vector<int> order;             // cut nodes, hungriest (need/avail) first
    uint64_t          cutNodes  = 0;
    uint64_t          cutPoints = 0;    // Σ avail over the cut == "usedAvail" in selectCut
};

// Verbatim port of LodManager::selectCut, with `availCap` doing the same job
// as BenchOptions::pointBudget elsewhere: a ceiling on the points the cut may
// CONTAIN (not on how many are visited/read, which is what bfsOrder/fileOrder
// bound instead) — the closest equivalent for an "at the same budget"
// comparison against BFS. The resulting order is the final cut sorted by
// descending hunger, i.e. the priority the algorithm itself used to decide
// what to refine (and, in production, roughly the order updateScene() would
// enqueue loads in).
SelectResult selectCutOrder(const ICloudSource& src, const ViewInfo& vi,
                            float spacingPx, int64_t availCap)
{
    SelectResult res;
    if (src.nodeCount() == 0) return res;
    const NodeDesc& root = src.node(0);
    if (!inFrustum(root.bmin, root.bmax, vi.frustum)) return res;

    const float ptsPerPx2 = 1.0f / std::max(0.01f, spacingPx * spacingPx);

    struct Item { float hunger; float need; float dist; int idx; };
    struct Less {
        bool operator()(const Item& a, const Item& b) const { return a.hunger < b.hunger; }
    };
    std::priority_queue<Item, std::vector<Item>, Less> pq;

    auto makeItem = [&](int idx) {
        const NodeDesc& n = src.node(idx);
        float dist = 0.f;
        const float area = projectedScreenAreaPx(n, vi, dist);
        const float need = std::max(1.0f, area * ptsPerPx2);
        const float hunger = need / static_cast<float>(std::max(1u, n.pointCount));
        return Item{ hunger, need, dist, idx };
    };

    std::unordered_map<int, CutNode> chosen;
    chosen.reserve(2048);
    int64_t usedAvail = 0;

    auto keep = [&](const Item& it) {
        const uint32_t avail = src.node(it.idx).pointCount;
        chosen[it.idx] = CutNode{ it.idx, it.need, it.dist, avail };
        usedAvail += static_cast<int64_t>(avail);
        pq.push(it);
    };

    keep(makeItem(0));

    while (!pq.empty()) {
        const Item it = pq.top(); pq.pop();
        const NodeDesc& nd = src.node(it.idx);
        if (!chosen.count(it.idx)) continue;
        if (nd.childMask == 0) continue;   // leaf

        int  kids[8]; int nk = 0;
        int64_t kidsPts = 0;
        int  nExisting = 0;
        for (int i = 0; i < 8; ++i) {
            if (nd.childIdx[i] < 0) continue;
            ++nExisting;
            const NodeDesc& cn = src.node(nd.childIdx[i]);
            if (inFrustum(cn.bmin, cn.bmax, vi.frustum)) {
                kids[nk++] = nd.childIdx[i];
                kidsPts += static_cast<int64_t>(cn.pointCount);
            }
        }
        if (nk == 0) continue;             // no visible children → keep parent

        if ((nk == nExisting && kidsPts <= static_cast<int64_t>(nd.pointCount)) ||
            static_cast<double>(it.need) <=
                std::sqrt(static_cast<double>(nd.pointCount) *
                          static_cast<double>(kidsPts)))
            continue;                      // this level already covers the need best

        if (usedAvail - static_cast<int64_t>(nd.pointCount) + kidsPts > availCap)
            break;
        if (static_cast<int>(chosen.size()) + nk - 1 > kMaxCutNodes)
            break;

        chosen.erase(it.idx);
        usedAvail -= static_cast<int64_t>(nd.pointCount);
        for (int j = 0; j < nk; ++j) keep(makeItem(kids[j]));
    }

    std::vector<CutNode> cut;
    cut.reserve(chosen.size());
    for (const auto& kv : chosen) cut.push_back(kv.second);
    std::sort(cut.begin(), cut.end(), [](const CutNode& a, const CutNode& b) {
        const float ha = a.need / static_cast<float>(std::max(1u, a.avail));
        const float hb = b.need / static_cast<float>(std::max(1u, b.avail));
        return ha > hb;
    });

    res.order.reserve(cut.size());
    for (const CutNode& c : cut) {
        res.order.push_back(c.idx);
        res.cutPoints += c.avail;
    }
    res.cutNodes = res.order.size();
    return res;
}

// Synthetic, deterministic camera framing the whole cloud from a corner (a
// straight top-down view would leave depth degenerate, understating what a
// real oblique view asks the LOD selection to do). Fixed viewport/FOV so the
// only thing that varies run to run is the octree the backend actually built
// — that is what makes the result comparable across backends and datasets.
ViewInfo makeSyntheticView(const ICloudSource& src, float spacingPx)
{
    (void)spacingPx;   // spacing is applied by the caller (ptsPerPx2), not the camera
    ViewInfo vi;
    const float* bmin = src.globalBmin();
    const float* bmax = src.globalBmax();
    const double center[3] = {
        (bmin[0] + bmax[0]) * 0.5, (bmin[1] + bmax[1]) * 0.5, (bmin[2] + bmax[2]) * 0.5
    };
    const double dx = bmax[0]-bmin[0], dy = bmax[1]-bmin[1], dz = bmax[2]-bmin[2];
    const double radius = std::max(1e-3, std::sqrt(dx*dx + dy*dy + dz*dz) * 0.5);

    constexpr double kViewportW = 1920.0, kViewportH = 1080.0;
    constexpr double kFovYDeg   = 50.0;
    const double aspect = kViewportW / kViewportH;
    const double fovY   = vtkMath::RadiansFromDegrees(kFovYDeg);

    // Distance that fits a sphere of `radius` entirely inside the vertical
    // half-angle cone, +15% margin so the root node's 1%-padded bbox test
    // never grazes the frustum boundary.
    const double dist = (radius / std::sin(fovY * 0.5)) * 1.15;
    const double dirLen = std::sqrt(3.0);
    const double dir[3] = { 1.0/dirLen, 1.0/dirLen, 1.0/dirLen };   // corner view

    vtkSmartPointer<vtkCamera> cam = vtkSmartPointer<vtkCamera>::New();
    cam->SetFocalPoint(center);
    cam->SetPosition(center[0] + dir[0]*dist,
                     center[1] + dir[1]*dist,
                     center[2] + dir[2]*dist);
    cam->SetViewUp(0, 0, 1);
    cam->SetViewAngle(kFovYDeg);
    cam->SetClippingRange(std::max(1e-3, dist - radius * 2.0), dist + radius * 2.0);

    vi.vpW = static_cast<float>(kViewportW);
    vi.vpH = static_cast<float>(kViewportH);
    cam->GetPosition(vi.camPos);
    cam->GetFrustumPlanes(aspect, vi.frustum);
    vi.focalPx = vi.vpH / (2.0 * std::tan(fovY * 0.5));
    if (vtkMatrix4x4* m = cam->GetCompositeProjectionTransformMatrix(aspect, -1.0, 1.0)) {
        std::copy_n(&m->Element[0][0], 16, vi.proj);
        vi.projValid = true;
    }
    return vi;
}

} // namespace priority

// ── Sector prefetch (point 4, benchmark-only path) ──────────────────────────
//
//   Merges the byte ranges (NodeDesc::dataOffset/pointCount) of the nodes
//   entering the prefetch window into contiguous blocks of at least
//   `blockBytes`, and issues ONE MADV_WILLNEED per block (via the same
//   FileMapping::willNeed() that OocCloud::prefetchNode already calls)
//   instead of one per node. OocCloud::prefetchNode itself is never touched —
//   this recovers the mapping's base pointer from nodeDataView(order[lo]),
//   which for a mapped backend is exactly (base + dataOffset), and its size
//   from storageBytes() (== mappedSize_ for OocCloud). Falls back to the
//   viewer's own per-node prefetchNode() when the backend isn't mapped, since
//   there is then no address range to merge at all.
void sectorPrefetch(const ICloudSource& src, const std::vector<int>& order,
                    size_t lo, size_t hi, int64_t blockBytes,
                    std::atomic<uint64_t>& madviseCalls)
{
    if (lo >= hi) return;

    const Point3f* firstView = src.nodeDataView(order[lo]);
    if (!firstView) {
        for (size_t j = lo; j < hi; ++j) src.prefetchNode(order[j]);
        madviseCalls.fetch_add(hi - lo, std::memory_order_relaxed);
        return;
    }

    const uint64_t firstOffset = src.node(order[lo]).dataOffset;
    const char* base = reinterpret_cast<const char*>(firstView) - firstOffset;
    const uint64_t mapSize = src.storageBytes();

    struct Range { uint64_t lo, hi; };
    std::vector<Range> ranges;
    ranges.reserve(hi - lo);
    for (size_t j = lo; j < hi; ++j) {
        const NodeDesc& nd = src.node(order[j]);
        const uint64_t len = static_cast<uint64_t>(nd.pointCount) * sizeof(Point3f);
        if (len == 0) continue;
        ranges.push_back({ nd.dataOffset, nd.dataOffset + len });
    }
    if (ranges.empty()) return;
    std::sort(ranges.begin(), ranges.end(),
             [](const Range& a, const Range& b) { return a.lo < b.lo; });

    // Sweep the sorted ranges, extending a running block while its SPAN
    // (not the sum of node sizes — nodes are not laid out contiguously by
    // the octree builder) stays under blockBytes, then flush one madvise
    // call for the whole span.
    uint64_t blockLo = ranges[0].lo, blockHi = ranges[0].hi;
    auto flush = [&]() {
        FileMapping::willNeed(base, mapSize, blockLo, blockHi - blockLo);
        madviseCalls.fetch_add(1, std::memory_order_relaxed);
    };
    for (size_t k = 1; k < ranges.size(); ++k) {
        const Range& r = ranges[k];
        if (r.lo <= blockHi || static_cast<int64_t>(r.hi - blockLo) <= blockBytes) {
            blockHi = std::max(blockHi, r.hi);
        } else {
            flush();
            blockLo = r.lo; blockHi = r.hi;
        }
    }
    flush();
}

// What one traversal observed about the points it decoded.
struct TraverseStats {
    uint64_t nodes = 0, points = 0;
    double   sum   = 0.0;                     // Σ(x+y+z)
    double   lo[3] = { 1e308,  1e308,  1e308};
    double   hi[3] = {-1e308, -1e308, -1e308};
    double   rgb[3] = {0, 0, 0};              // colour sums
    uint64_t cpuNanos = 0;                    // Σ per-thread CPU time (point 3)
};

// Current thread's CPU time, nanoseconds. POSIX only (CLOCK_THREAD_CPUTIME_ID
// has no Windows equivalent wired up here); returns 0 there, same pattern as
// FileMapping::willNeed's Windows stub — distinguishing CPU-bound from
// page-fault-wait-bound is a nice-to-have this benchmark does not need to
// block on for a platform not used to run it today.
uint64_t threadCpuNanos()
{
#if !defined(_WIN32)
    struct timespec ts{};
    if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts) == 0)
        return static_cast<uint64_t>(ts.tv_sec) * 1'000'000'000ull
             + static_cast<uint64_t>(ts.tv_nsec);
#endif
    return 0;
}

// Loads every node in `order` and folds its points into the stats above.
// Touching every point is deliberate: it forces the pages in, it stops the
// optimiser from deleting the load, and the resulting fingerprint catches a
// backend that "succeeds" while decoding garbage.
//
// `prefetchWindow` > 0 keeps that many nodes requested (prefetchNode) ahead of
// the readers, the way LodManager requests each node as it enqueues it.
//
// `sectorBlockBytes` > 0 switches the prefetch issuance from one
// MADV_WILLNEED per node to sectorPrefetch()'s merged-range version (point
// 4); `madviseCalls`, when non-null, counts however many calls either path
// actually issued so the two can be compared at parity of everything else.
TraverseStats traverse(const ICloudSource& src, const std::vector<int>& order,
                       int threads, size_t prefetchWindow,
                       int64_t sectorBlockBytes = 0,
                       std::atomic<uint64_t>* madviseCalls = nullptr)
{
    std::atomic<size_t>        cursor{0};
    std::atomic<size_t>        issued{0};   // order[0, issued) already prefetched
    std::vector<TraverseStats> partial(static_cast<size_t>(std::max(1, threads)));
    std::atomic<uint64_t>      localCalls{0};
    std::atomic<uint64_t>&     calls = madviseCalls ? *madviseCalls : localCalls;

    auto worker = [&](int slot) {
        TraverseStats st;
        std::vector<Point3f> buf;
        const uint64_t cpuT0 = threadCpuNanos();

        for (;;) {
            const size_t i = cursor.fetch_add(1, std::memory_order_relaxed);
            if (i >= order.size()) break;

            if (prefetchWindow) {
                const size_t want = std::min(order.size(), i + prefetchWindow);
                size_t have = issued.load(std::memory_order_relaxed);
                while (have < want
                       && !issued.compare_exchange_weak(have, want, std::memory_order_relaxed)) {}
                if (have < want) {
                    if (sectorBlockBytes > 0) {
                        sectorPrefetch(src, order, have, want, sectorBlockBytes, calls);
                    } else {
                        for (size_t j = have; j < want; ++j) {
                            src.prefetchNode(order[j]);
                            calls.fetch_add(1, std::memory_order_relaxed);
                        }
                    }
                }
            }

            const int nodeIdx = order[i];
            const uint32_t pointCount = src.nodeDataCount(nodeIdx);
            const Point3f* points = src.nodeDataView(nodeIdx);
            if (!points) {
                if (!src.loadNodeData(nodeIdx, buf)) continue;
                points = buf.data();
            }
            ++st.nodes;
            st.points += pointCount;

            double sx = 0, sy = 0, sz = 0, sr = 0, sg = 0, sb = 0;
            for (uint32_t pointIdx = 0; pointIdx < pointCount; ++pointIdx) {
                const Point3f& p = points[pointIdx];
                sx += p.x; sy += p.y; sz += p.z;
                sr += p.r; sg += p.g; sb += p.b;
                st.lo[0] = std::min(st.lo[0], double(p.x));
                st.lo[1] = std::min(st.lo[1], double(p.y));
                st.lo[2] = std::min(st.lo[2], double(p.z));
                st.hi[0] = std::max(st.hi[0], double(p.x));
                st.hi[1] = std::max(st.hi[1], double(p.y));
                st.hi[2] = std::max(st.hi[2], double(p.z));
            }
            st.sum += sx + sy + sz;
            st.rgb[0] += sr; st.rgb[1] += sg; st.rgb[2] += sb;
        }
        const uint64_t cpuT1 = threadCpuNanos();
        st.cpuNanos = (cpuT1 > cpuT0) ? (cpuT1 - cpuT0) : 0;
        partial[static_cast<size_t>(slot)] = st;
    };

    if (threads <= 1) {
        worker(0);
    } else {
        std::vector<std::thread> pool;
        pool.reserve(static_cast<size_t>(threads));
        for (int t = 0; t < threads; ++t) pool.emplace_back(worker, t);
        for (auto& t : pool) t.join();
    }

    TraverseStats total;
    for (const TraverseStats& p : partial) {
        total.nodes    += p.nodes;
        total.points   += p.points;
        total.sum      += p.sum;
        total.cpuNanos += p.cpuNanos;   // Σ across threads, not max: total CPU-seconds spent
        for (int a = 0; a < 3; ++a) {
            total.lo[a]  = std::min(total.lo[a], p.lo[a]);
            total.hi[a]  = std::max(total.hi[a], p.hi[a]);
            total.rgb[a] += p.rgb[a];
        }
    }
    return total;
}

QString fmtBytes(uint64_t b)
{
    if (b >= (1ull << 30)) return QString::number(b / double(1ull << 30), 'f', 2) + " GB";
    if (b >= (1ull << 20)) return QString::number(b / double(1ull << 20), 'f', 2) + " MB";
    if (b >= (1ull << 10)) return QString::number(b / double(1ull << 10), 'f', 2) + " KB";
    return QString::number(b) + " B";
}

QString fmtCount(uint64_t n)
{
    if (n >= 1000000000ull) return QString::number(n / 1e9, 'f', 2) + " G";
    if (n >= 1000000ull)    return QString::number(n / 1e6, 'f', 2) + " M";
    if (n >= 1000ull)       return QString::number(n / 1e3, 'f', 1) + " k";
    return QString::number(n);
}

// Ratio of b to a, printed as "×N" or "—" when it is undefined. Uses
// significant digits rather than fixed decimals so a 200× speed gap does not
// collapse to "×0.00" in the reciprocal direction.
QString ratio(double a, double b)
{
    if (a <= 0.0 || b <= 0.0) return "—";
    return QString("×%1").arg(b / a, 0, 'g', 3);
}

} // namespace

// ── runCloudBenchmark (open source) ─────────────────────────────────────────

void runCloudBenchmark(ICloudSource& src, const BenchOptions& opt, BenchResult& out)
{
    out.backend         = src.backendName();
    out.path            = src.sourcePath();
    out.details         = src.formatDetails();
    out.totalPoints     = src.totalPoints();
    out.nodeCount       = static_cast<uint64_t>(src.nodeCount());
    out.storageBytes    = src.storageBytes();
    out.zeroCopyCapable = src.isMapped();

    for (int i = 0; i < src.nodeCount(); ++i)
        out.maxLevel = std::max(out.maxLevel, src.node(i).level);

    const int ffThreads = opt.firstFrameThreads > 0
                        ? opt.firstFrameThreads
                        : (opt.threads > 0 ? opt.threads : ICloudSource::ioThreadCount());
    out.firstFrameThreads = ffThreads;

    // ── First frame ──────────────────────────────────────────────────────────
    // Nothing can be drawn before this completes, so it is the latency between
    // "file opened" and "cloud on screen". Sampled twice — cold on the first
    // touch, then warm with the pages resident — because the two answer
    // different questions and differ by more than an order of magnitude. See
    // the header for why one number alone was misleading.
    {
        const std::vector<int> ffOrder = bfsOrder(src, opt.firstFramePoints);
        // As LodManager::preloadTopLevels: every read is started up front, then
        // the nodes are resolved on the node-load pool (ffThreads readers).
        const size_t ffWindow = opt.prefetch ? ffOrder.size() : 0;

        src.metrics().reset();
        const auto t0 = Clock::now();
        traverse(src, ffOrder, ffThreads, ffWindow);
        out.firstFrameMs = msSince(t0);

        // Best-of, same reasoning as the traversal: the fastest repeat is the
        // closest available estimate of the work with I/O out of the way.
        for (int rep = 0; rep < std::max(1, opt.firstFrameWarmRepeats); ++rep) {
            src.metrics().reset();
            const auto t1 = Clock::now();
            traverse(src, ffOrder, ffThreads, ffWindow);
            const double ms = msSince(t1);
            if (rep == 0 || ms < out.firstFrameWarmMs) out.firstFrameWarmMs = ms;
        }
    }

    // ── First frame, level-capped (point 2) ──────────────────────────────────
    // Replays LodManager::preloadTopLevels(opt.firstFrameMaxLevel) exactly —
    // BFS truncated by LEVEL, not by points. Always measured, next to the
    // points-budget pass above rather than instead of it: see BenchOptions.
    {
        const std::vector<int> lvlOrder = levelOrder(src, opt.firstFrameMaxLevel);
        const size_t lvlWindow = opt.prefetch ? lvlOrder.size() : 0;

        src.metrics().reset();
        const auto t0 = Clock::now();
        const TraverseStats st0 = traverse(src, lvlOrder, ffThreads, lvlWindow);
        out.firstFrameLevelMs     = msSince(t0);
        out.firstFrameLevelNodes  = st0.nodes;
        out.firstFrameLevelPoints = st0.points;

        for (int rep = 0; rep < std::max(1, opt.firstFrameWarmRepeats); ++rep) {
            src.metrics().reset();
            const auto t1 = Clock::now();
            traverse(src, lvlOrder, ffThreads, lvlWindow);
            const double ms = msSince(t1);
            if (rep == 0 || ms < out.firstFrameLevelWarmMs) out.firstFrameLevelWarmMs = ms;
        }
    }

    // ── Traversal ────────────────────────────────────────────────────────────
    std::vector<int> order;
    switch (opt.order) {
    case BenchOptions::Order::FileOrder:
        order = fileOrder(src, opt.pointBudget);
        out.order = "file";
        break;
    case BenchOptions::Order::Priority: {
        // Point 1: replay LodManager::selectCut against a synthetic camera,
        // using pointBudget as the cut's availCap (same role it plays for
        // bfsOrder/fileOrder: a ceiling at which the two orders are directly
        // comparable). Divergence against BFS at the same budget is recorded
        // below so the report can quantify it, not just assert it.
        const priority::ViewInfo vi = priority::makeSyntheticView(src, opt.prioritySpacingPx);
        const priority::SelectResult sel =
            priority::selectCutOrder(src, vi, opt.prioritySpacingPx, opt.pointBudget);
        order = sel.order;
        out.order = "priority";

        const std::vector<int> bfsCmp = bfsOrder(src, opt.pointBudget);
        out.bfsCompareNodes = bfsCmp.size();
        uint64_t bfsPts = 0;
        for (int idx : bfsCmp) bfsPts += src.nodeDataCount(idx);
        out.bfsComparePoints = bfsPts;
        break;
    }
    case BenchOptions::Order::Bfs:
    default:
        order = bfsOrder(src, opt.pointBudget);
        out.order = "bfs";
        break;
    }

    // Default: the same reader count LodManager actually uses for node loads
    // (its dedicated nodeLoadPool_, sized by ICloudSource::ioThreadCount() —
    // NOT QThreadPool::globalInstance(), which the viewer reserves for
    // CPU-bound background work). Sharing the one formula is what keeps this
    // number honest about "what happens in the application" instead of
    // drifting into a benchmark-only figure.
    const int threads = opt.threads > 0 ? opt.threads : ICloudSource::ioThreadCount();
    // Read-ahead depth as in the viewer (ICloudSource::kReadAheadDepth);
    // OOC_BENCH_WINDOW overrides it for A/B runs.
    size_t window = opt.prefetch ? static_cast<size_t>(ICloudSource::kReadAheadDepth) : 0;
    if (const char* w = std::getenv("OOC_BENCH_WINDOW"))
        if (opt.prefetch) window = std::strtoull(w, nullptr, 10);
    const int64_t sectorBytes =
        (opt.prefetchMode == BenchOptions::Prefetch::Sector) ? opt.sectorBlockBytes : 0;
    out.threads  = threads;
    out.prefetch = opt.prefetch;

    // Set once, before the first repeat: the advice describes the access
    // pattern, and re-issuing it between repeats would measure the madvise
    // call as much as its effect.
    if (opt.madviseRandom) src.adviseSequentialScan(false);

    out.traverseMs = 0.0;
    for (int rep = 0; rep < std::max(1, opt.repeats); ++rep) {
        src.metrics().reset();
        std::atomic<uint64_t> madviseCalls{0};

        const auto t0 = Clock::now();
        const TraverseStats st = traverse(src, order, threads, window, sectorBytes, &madviseCalls);
        const double ms = msSince(t0);

        // Best-of, not mean: a slow repeat measures whatever else the machine
        // was doing, while the fastest is the closest available estimate of the
        // work the backend actually requires.
        if (rep == 0 || ms < out.traverseMs) {
            out.traverseMs   = ms;
            out.nodesVisited = st.nodes;
            out.pointsRead   = st.points;
            out.checksum     = st.sum;
            out.traverseCpuMs = st.cpuNanos / 1.0e6;
            out.prefetchCalls = madviseCalls.load(std::memory_order_relaxed);
            for (int a = 0; a < 3; ++a) {
                out.extent[a]  = (st.hi[a] >= st.lo[a]) ? st.hi[a] - st.lo[a] : 0.0;
                out.meanRgb[a] = st.points ? st.rgb[a] / double(st.points) : 0.0;
            }

            const auto m = src.metrics().snapshot();
            out.storageBytesRead    = m.storageBytesRead;
            out.pointBytesDelivered = m.pointBytesDelivered;
            out.ioMs                = m.ioNanos     / 1.0e6;
            out.decodeMs            = m.decodeNanos / 1.0e6;
        }
    }

    // ── Derived figures ──────────────────────────────────────────────────────
    out.completeTraversal =
        out.totalPoints > 0 && out.pointsRead >= out.totalPoints;

    if (out.totalPoints)
        out.diskBytesPerPoint = double(out.storageBytes) / double(out.totalPoints);
    if (out.pointsRead) {
        out.trafficBytesPerPoint = double(out.storageBytesRead) / double(out.pointsRead);
        if (out.traverseMs > 0.0)
            out.throughputMptsPerSec = double(out.pointsRead) / (out.traverseMs * 1000.0);
    }
    if (out.storageBytesRead)
        out.expansionFactor = double(out.pointBytesDelivered) / double(out.storageBytesRead);
}

// ── runCloudBenchmark (by path) ─────────────────────────────────────────────

bool runCloudBenchmark(const QString& path, const BenchOptions& opt,
                       BenchResult& out, QString* error)
{
    const auto t0 = Clock::now();
    auto src = openCloudSource(path, error);
    const double openMs = msSince(t0);
    if (!src) return false;

    runCloudBenchmark(*src, opt, out);
    out.openMs = openMs;
    return true;
}

// ── Reporting ───────────────────────────────────────────────────────────────

QString formatBenchReport(const BenchResult& r)
{
    QString s;
    s += QString("── %1 — %2\n").arg(r.backend, QFileInfo(r.path).fileName());
    s += QString("   %1\n\n").arg(r.details);

    s += QString("   points              %1\n").arg(fmtCount(r.totalPoints));
    s += QString("   nodes               %1  (depth %2)\n")
             .arg(fmtCount(r.nodeCount)).arg(r.maxLevel);
    s += QString("   file on disk        %1  (%2 B/point)\n")
             .arg(fmtBytes(r.storageBytes), QString::number(r.diskBytesPerPoint, 'f', 2));
    s += QString("   zero-copy views     %1\n")
             .arg(r.zeroCopyCapable ? "yes (points served straight from mmap)"
                                    : "no (every node must be decoded)");
    s += QString("   loaders             %1 thread(s), read-ahead %2\n\n")
             .arg(r.threads)
             .arg(r.prefetch ? QString("%1 nodes").arg(ICloudSource::kMaxLoadsInFlight)
                             : QString("off"));

    s += QString("   open index          %1 ms\n").arg(r.openMs, 0, 'f', 1);
    s += QString("   first frame  cold   %1 ms  (first touch, pages not resident, %2 readers)\n")
             .arg(r.firstFrameMs, 0, 'f', 1).arg(r.firstFrameThreads);
    s += QString("                warm   %1 ms  (pages resident, best of repeats)\n")
             .arg(r.firstFrameWarmMs, 0, 'f', 1);
    s += QString("   first frame  level-capped  cold %1 ms / warm %2 ms  (%3 nodes, %4 points)\n")
             .arg(r.firstFrameLevelMs, 0, 'f', 1)
             .arg(r.firstFrameLevelWarmMs, 0, 'f', 1)
             .arg(fmtCount(r.firstFrameLevelNodes), fmtCount(r.firstFrameLevelPoints));
    s += QString("   traversal (%5)      %1 ms  (%2 nodes, %3 points, %4 prefetch calls)\n")
             .arg(r.traverseMs, 0, 'f', 1)
             .arg(fmtCount(r.nodesVisited), fmtCount(r.pointsRead))
             .arg(r.prefetchCalls)
             .arg(r.order);
    s += QString("     ├ fetch bytes     %1 ms\n").arg(r.ioMs,     0, 'f', 1);
    s += QString("     ├ decode          %1 ms\n").arg(r.decodeMs, 0, 'f', 1);
    s += QString("     └ cpu (Σ threads) %1 ms  (%2× wall — %3)\n\n")
             .arg(r.traverseCpuMs, 0, 'f', 1)
             .arg(r.traverseMs > 0 ? r.traverseCpuMs / r.traverseMs : 0.0, 0, 'f', 2)
             .arg(r.traverseCpuMs <= 0.0
                      ? "no thread-CPU-time API on this platform"
                      : (r.traverseCpuMs / std::max(0.001, r.traverseMs) < r.threads * 0.5
                             ? "I/O/page-fault-wait bound"
                             : "CPU bound"));
    if (r.order == "priority") {
        const double divPct = r.bfsComparePoints > 0
            ? 100.0 * (double(r.pointsRead) - double(r.bfsComparePoints)) / double(r.bfsComparePoints)
            : 0.0;
        s += QString("   priority vs BFS     %1 nodes / %2 points selected "
                     "(BFS at same budget: %3 nodes / %4 points, %5%6)\n\n")
                 .arg(fmtCount(r.nodesVisited), fmtCount(r.pointsRead))
                 .arg(fmtCount(r.bfsCompareNodes), fmtCount(r.bfsComparePoints))
                 .arg(divPct >= 0 ? "+" : "")
                 .arg(divPct, 0, 'f', 1);
    }

    s += QString("   throughput          %1 Mpt/s\n")
             .arg(r.throughputMptsPerSec, 0, 'f', 2);
    s += QString("   file traffic        %1  (%2 B/point read)\n")
             .arg(fmtBytes(r.storageBytesRead),
                  QString::number(r.trafficBytesPerPoint, 'f', 2));
    s += QString("   expansion on read   %1  (16 B/point delivered)\n\n")
             .arg(r.expansionFactor > 0
                      ? QString("×%1").arg(r.expansionFactor, 0, 'f', 2)
                      : QString("—"));

    s += QString("   decoded extent      %1 × %2 × %3\n")
             .arg(r.extent[0], 0, 'f', 3)
             .arg(r.extent[1], 0, 'f', 3)
             .arg(r.extent[2], 0, 'f', 3);
    s += QString("   mean colour         %1 / %2 / %3\n")
             .arg(r.meanRgb[0], 0, 'f', 1)
             .arg(r.meanRgb[1], 0, 'f', 1)
             .arg(r.meanRgb[2], 0, 'f', 1);
    s += QString("   checksum            %1\n").arg(r.checksum, 0, 'g', 10);
    return s;
}

QString formatBenchComparison(const BenchResult& a, const BenchResult& b)
{
    auto row = [](const QString& label, const QString& x, const QString& y,
                  const QString& rel) {
        return QString("   %1 %2 %3 %4\n")
            .arg(label,  -22)
            .arg(x,      -16)
            .arg(y,      -16)
            .arg(rel);
    };

    QString s;
    s += "── Backend comparison ───────────────────────────────────────────────\n";
    s += row("", a.backend, b.backend, "b/a");
    s += "   ───────────────────────────────────────────────────────────────\n";
    s += row("file on disk", fmtBytes(a.storageBytes), fmtBytes(b.storageBytes),
             ratio(double(a.storageBytes), double(b.storageBytes)));
    s += row("bytes / point", QString::number(a.diskBytesPerPoint, 'f', 2),
             QString::number(b.diskBytesPerPoint, 'f', 2),
             ratio(a.diskBytesPerPoint, b.diskBytesPerPoint));
    s += row("open index", QString::number(a.openMs, 'f', 1) + " ms",
             QString::number(b.openMs, 'f', 1) + " ms",
             ratio(a.openMs, b.openMs));
    s += row("first frame (cold)", QString::number(a.firstFrameMs, 'f', 1) + " ms",
             QString::number(b.firstFrameMs, 'f', 1) + " ms",
             ratio(a.firstFrameMs, b.firstFrameMs));
    s += row("first frame (warm)", QString::number(a.firstFrameWarmMs, 'f', 1) + " ms",
             QString::number(b.firstFrameWarmMs, 'f', 1) + " ms",
             ratio(a.firstFrameWarmMs, b.firstFrameWarmMs));
    s += row("traversal", QString::number(a.traverseMs, 'f', 1) + " ms",
             QString::number(b.traverseMs, 'f', 1) + " ms",
             ratio(a.traverseMs, b.traverseMs));
    s += row("throughput", QString::number(a.throughputMptsPerSec, 'f', 2) + " Mpt/s",
             QString::number(b.throughputMptsPerSec, 'f', 2) + " Mpt/s",
             ratio(a.throughputMptsPerSec, b.throughputMptsPerSec));
    s += row("read traffic", fmtBytes(a.storageBytesRead), fmtBytes(b.storageBytesRead),
             ratio(double(a.storageBytesRead), double(b.storageBytesRead)));
    s += row("decode time", QString::number(a.decodeMs, 'f', 1) + " ms",
             QString::number(b.decodeMs, 'f', 1) + " ms",
             ratio(a.decodeMs, b.decodeMs));

    // ── Did the two backends actually decode the same cloud? ─────────────────
    //   Everything above is meaningless if they didn't. Which checks are valid
    //   depends on whether the traversals ran to completion:
    //
    //   complete   point count, extent and mean colour all apply, covering the
    //              three ways a backend can be subtly wrong — dropping points,
    //              mis-scaling coordinates, mis-reading colour.
    //   truncated  the budget stopped each descent on a different subset (the
    //              two octrees have different shapes, so "the first N points in
    //              BFS order" is not the same N points), and only extent still
    //              means anything. Comparing colour here would report a
    //              mismatch that is pure sampling, not a decode error.
    //
    //   Tolerances are loose on purpose — the files went through independent
    //   quantisation, so exact equality is not expected, only agreement.
    const bool full = a.completeTraversal && b.completeTraversal;

    QStringList mismatch;
    for (int i = 0; i < 3; ++i) {
        const double scale = std::max({std::abs(a.extent[i]), std::abs(b.extent[i]), 1e-9});
        if (std::abs(a.extent[i] - b.extent[i]) / scale > 0.01)
            mismatch << QString("extent[%1] %2 vs %3").arg(i)
                            .arg(a.extent[i], 0, 'f', 3)
                            .arg(b.extent[i], 0, 'f', 3);
    }
    if (full) {
        if (a.pointsRead != b.pointsRead)
            mismatch << QString("point count %1 vs %2")
                            .arg(fmtCount(a.pointsRead), fmtCount(b.pointsRead));
        for (int i = 0; i < 3; ++i)
            if (std::abs(a.meanRgb[i] - b.meanRgb[i]) > 2.0)
                mismatch << QString("mean colour[%1] %2 vs %3").arg(i)
                                .arg(a.meanRgb[i], 0, 'f', 1)
                                .arg(b.meanRgb[i], 0, 'f', 1);
    }

    s += "\n";
    if (!mismatch.isEmpty()) {
        s += "   ⚠ the two files did NOT decode to the same cloud — the timings\n"
             "     above compare different work and mean nothing:\n";
        for (const QString& m : mismatch) s += "       · " + m + "\n";
    } else if (full) {
        s += QString("   ✓ same cloud: %1 points, extent %2 × %3 × %4, "
                     "mean colour %5/%6/%7\n")
                 .arg(fmtCount(a.pointsRead))
                 .arg(a.extent[0], 0, 'f', 2).arg(a.extent[1], 0, 'f', 2)
                 .arg(a.extent[2], 0, 'f', 2)
                 .arg(a.meanRgb[0], 0, 'f', 0).arg(a.meanRgb[1], 0, 'f', 0)
                 .arg(a.meanRgb[2], 0, 'f', 0);
    } else {
        s += QString("   ✓ same extent: %1 × %2 × %3\n")
                 .arg(a.extent[0], 0, 'f', 2).arg(a.extent[1], 0, 'f', 2)
                 .arg(a.extent[2], 0, 'f', 2);
        s += QString("   ↯ partial check: the budget stopped the descent early "
                     "(%1 / %2 points),\n"
                     "     so the two backends decoded different subsets and "
                     "point count and\n"
                     "     colour are not comparable. Per-point timings above "
                     "still are.\n"
                     "     Use --budget 0 for a full-traversal content check.\n")
                 .arg(fmtCount(std::max(a.pointsRead, b.pointsRead)))
                 .arg(fmtCount(std::max(a.totalPoints, b.totalPoints)));
    }
    return s;
}

QString benchCsvHeader()
{
    return "backend,file,points,nodes,max_level,disk_bytes,disk_bytes_per_point,"
           "zero_copy,open_ms,first_frame_ms,first_frame_warm_ms,traverse_ms,"
           "nodes_visited,points_read,"
           "read_bytes,read_bytes_per_point,expansion,io_ms,decode_ms,mpts_per_sec,"
           "extent_x,extent_y,extent_z,mean_r,mean_g,mean_b,threads,prefetch,"
           // Appended columns, existing ones left untouched (schema stays
           // retro-compatible — see CloudBenchmark.h BenchOptions comments):
           "order,traverse_cpu_ms,prefetch_calls,"
           "first_frame_level_ms,first_frame_level_warm_ms,"
           "first_frame_level_nodes,first_frame_level_points,"
           "bfs_compare_nodes,bfs_compare_points,first_frame_threads";
}

QString benchCsvRow(const BenchResult& r)
{
    return QString("%1,%2,%3,%4,%5,%6,%7,%8,%9,%10,%11,%12,%13,%14,%15,%16,%17,%18,%19,%20")
        .arg(r.backend, QFileInfo(r.path).fileName())
        .arg(r.totalPoints).arg(r.nodeCount).arg(r.maxLevel).arg(r.storageBytes)
        .arg(r.diskBytesPerPoint, 0, 'f', 4)
        .arg(r.zeroCopyCapable ? 1 : 0)
        .arg(r.openMs, 0, 'f', 3).arg(r.firstFrameMs, 0, 'f', 3)
        .arg(r.firstFrameWarmMs, 0, 'f', 3)
        .arg(r.traverseMs, 0, 'f', 3)
        .arg(r.nodesVisited).arg(r.pointsRead).arg(r.storageBytesRead)
        .arg(r.trafficBytesPerPoint, 0, 'f', 4)
        .arg(r.expansionFactor, 0, 'f', 4)
        .arg(r.ioMs, 0, 'f', 3).arg(r.decodeMs, 0, 'f', 3)
        .arg(r.throughputMptsPerSec, 0, 'f', 4)
         + QString(",%1,%2,%3,%4,%5,%6")
        .arg(r.extent[0],  0, 'f', 4).arg(r.extent[1],  0, 'f', 4)
        .arg(r.extent[2],  0, 'f', 4)
        .arg(r.meanRgb[0], 0, 'f', 2).arg(r.meanRgb[1], 0, 'f', 2)
        .arg(r.meanRgb[2], 0, 'f', 2)
         + QString(",%1,%2").arg(r.threads).arg(r.prefetch ? 1 : 0)
         + QString(",%1,%2,%3,%4,%5,%6,%7,%8,%9")
        .arg(r.order)
        .arg(r.traverseCpuMs, 0, 'f', 3)
        .arg(r.prefetchCalls)
        .arg(r.firstFrameLevelMs, 0, 'f', 3)
        .arg(r.firstFrameLevelWarmMs, 0, 'f', 3)
        .arg(r.firstFrameLevelNodes)
        .arg(r.firstFrameLevelPoints)
        .arg(r.bfsCompareNodes)
        .arg(r.bfsComparePoints)
         + QString(",%1").arg(r.firstFrameThreads);
}
