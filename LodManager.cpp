#include "LodManager.h"
#include <vtkRenderer.h>
#include <vtkCamera.h>
#include <vtkMath.h>
#include <vtkRenderWindow.h>
#include <vtkPoints.h>
#include <vtkCellArray.h>
#include <vtkPolyData.h>
#include <vtkFloatArray.h>
#include <vtkIdTypeArray.h>
#include <vtkUnsignedCharArray.h>
#include <vtkPointData.h>
#include <vtkPolyDataMapper.h>
#include <vtkActor.h>
#include <vtkProperty.h>
#include <QtConcurrent/QtConcurrent>
#include <QFutureWatcher>
#include <algorithm>
#include <cmath>
#include <numeric>
#include <queue>

static constexpr float   kInteractSseMul  = 8.0f;
static constexpr int64_t kInteractBudget  = 500'000;
static constexpr int64_t kStillBudget     = 5'000'000;  // 5 M pts max for still view
static constexpr int     kMaxConcurrent   = 16;         // max parallel async loads

// ── Construction / destruction ───────────────────────────────────────────────

LodManager::LodManager(OocCloud* cloud, vtkRenderer* renderer, QObject* parent)
    : QObject(parent), cloud_(cloud), renderer_(renderer)
{
    mapper_ = vtkSmartPointer<vtkPolyDataMapper>::New();
    mapper_->SetScalarVisibility(true);
    mapper_->SetColorModeToDirectScalars();

    actor_ = vtkSmartPointer<vtkActor>::New();
    actor_->SetMapper(mapper_);
    actor_->GetProperty()->SetRepresentationToPoints();
    actor_->GetProperty()->SetPointSize(2.0f);
    actor_->GetProperty()->LightingOff();   // points have no normals; skip lighting

    // Pre-load the top LOD levels synchronously so the first frame shows full
    // coarse coverage rather than a partial cloud.
    // Level 0: 1 node,   ~8 k pts,   ~128 KB
    // Level 1: ≤8 nodes, ~64 k pts,  ~1 MB
    // Level 2: ≤64,      ~512 k pts, ~8 MB   → instant with mmap page cache
    preloadTopLevels(2);

    // Batch timer: coalesces all onNodeReady() calls that arrive within 16ms
    // (≈ one frame at 60fps) into a single rebuild + render.
    batchTimer_ = new QTimer(this);
    batchTimer_->setSingleShot(true);
    batchTimer_->setInterval(16);
    connect(batchTimer_, &QTimer::timeout, this, &LodManager::onBatchTimeout);
}

LodManager::~LodManager()
{
    if (actorInScene_) renderer_->RemoveActor(actor_);
}

// ── Per-frame scene update ───────────────────────────────────────────────────

void LodManager::updateScene()
{
    auto* cam  = renderer_->GetActiveCamera();
    int*  vwsz = renderer_->GetRenderWindow()->GetSize();
    float vpH  = static_cast<float>(vwsz[1]);
    float vpW  = static_cast<float>(vwsz[0]);
    double aspect = (vpH > 0.0f) ? static_cast<double>(vpW) / vpH : 1.0;

    // Reset clipping range from the FULL cloud AABB, not from the current
    // actor bounds (which only cover the active LOD subset).
    // Without this, VTK tightens the far plane on each Render() call based
    // on current actor bounds → GetFrustumPlanes() returns a shorter far
    // plane → far nodes fail the frustum test → actor bounds shrink further
    // → feedback loop that progressively hides nodes in distant areas.
    {
        const float* gb0 = cloud_->globalBmin();
        const float* gb1 = cloud_->globalBmax();
        renderer_->ResetCameraClippingRange(
            gb0[0], gb1[0], gb0[1], gb1[1], gb0[2], gb1[2]);
    }

    double camPos[3];
    cam->GetPosition(camPos);

    double frustumPlanes[24];
    cam->GetFrustumPlanes(aspect, frustumPlanes);

    double fovY_rad = vtkMath::RadiansFromDegrees(cam->GetViewAngle());
    double focalPx  = vpH / (2.0 * std::tan(fovY_rad * 0.5));

    float   effSse  = baseSse_ * (interacting_ ? kInteractSseMul : 1.0f);
    int64_t budget  = interacting_ ? kInteractBudget : kStillBudget;

    // ── 1. Greedy SSE selection → wanted node list (full coverage ≤ budget) ──
    std::vector<int> wanted;
    selectNodes(frustumPlanes, camPos[0], camPos[1], camPos[2],
                focalPx, effSse, budget, wanted);

    // ── 2. Build renderable set with ancestor fallback ────────────────────────
    //
    //   For each wanted node:
    //   • If already cached → show it at target LOD.
    //   • If not cached     → enqueue its load AND show its nearest cached
    //                         ancestor as a coarse placeholder.
    //   This guarantees full cloud coverage from frame 1 (top levels are
    //   preloaded in the constructor) and progressively refines as loads arrive.
    std::unordered_set<int> renderableSet;
    renderableSet.reserve(wanted.size() * 2);

    for (int idx : wanted) {
        if (ready_.count(idx)) {
            renderableSet.insert(idx);
        } else {
            // Walk up the tree to find the finest cached ancestor
            int anc = cloud_->parentOf(idx);
            while (anc >= 0 && !ready_.count(anc))
                anc = cloud_->parentOf(anc);
            if (anc >= 0) renderableSet.insert(anc);

            if (!loading_.count(idx))
                enqueueLoad(idx);
        }
    }

    std::vector<int> renderable(renderableSet.begin(), renderableSet.end());
    std::sort(renderable.begin(), renderable.end());

    // ── 3. Rebuild only when the renderable set changed ──────────────────────
    if (renderable == lastRendered_) return;
    lastRendered_ = renderable;

    if (renderable.empty()) {
        if (actorInScene_) {
            renderer_->RemoveActor(actor_);
            actorInScene_ = false;
        }
        visibleCount_  = 0;
        visiblePoints_ = 0;
        return;
    }

    rebuildCloud(renderable);

    if (!actorInScene_) {
        renderer_->AddActor(actor_);
        actorInScene_ = true;
    }
    visibleCount_ = static_cast<int>(renderable.size());
    visiblePoints_ = 0;
    for (int idx : renderable)
        visiblePoints_ += static_cast<int>(cloud_->node(idx).pointCount);
}

// ── Greedy screen-space-error node selection ─────────────────────────────────
//
//   Maintains a working set of nodes that ALWAYS tiles the entire visible
//   volume.  It starts as {root} and is refined greedily:
//
//     repeat:
//       pop the node with the LARGEST projected on-screen diameter
//       if it is a leaf or already accurate enough  → leave it (final)
//       gather its children that intersect the frustum
//       if replacing the node with those children still fits the budget
//            → do the swap (same space, more detail)  and re-queue the children
//       else → leave the node coarse (final)
//
//   Because every refinement replaces a node only with children that cover the
//   same space, the set never develops a hole — the whole model stays visible.
//   Because a refinement is only committed when the running point total stays
//   ≤ budget, the result never overflows the downstream rebuild cap, so no
//   region is ever dropped by a point-count truncation.  Detail is spent on the
//   biggest on-screen nodes first, independent of octree/traversal order, so
//   no corner (e.g. top-right) is ever starved.

void LodManager::selectNodes(const double frustumPlanes[24],
                              double camX, double camY, double camZ,
                              double focalPx, float effSse, int64_t budget,
                              std::vector<int>& wanted)
{
    const NodeDesc& root = cloud_->node(0);
    if (!inFrustum(root.bmin, root.bmax, frustumPlanes)) return;  // nothing visible

    struct Item { float projPx; int idx; };
    struct Less { bool operator()(const Item& a, const Item& b) const {
        return a.projPx < b.projPx;            // max-heap: largest projPx on top
    }};
    std::priority_queue<Item, std::vector<Item>, Less> pq;

    // Working set = nodes currently chosen to render.  A node leaves the set
    // only when it is refined into its children.
    std::unordered_set<int> chosen;
    chosen.reserve(2048);

    int64_t used = static_cast<int64_t>(root.pointCount);
    chosen.insert(0);
    pq.push({ projectedDiamPx(root.bmin, root.bmax, camX, camY, camZ, focalPx), 0 });

    while (!pq.empty()) {
        Item it = pq.top(); pq.pop();
        const NodeDesc& nd = cloud_->node(it.idx);

        bool isLeaf = (nd.childMask == 0);
        if (isLeaf || it.projPx <= effSse)
            continue;                          // accurate enough → keep as final

        // Gather in-frustum children and their combined point cost.
        int  kids[8]; int nk = 0;
        int64_t kidsPts = 0;
        for (int i = 0; i < 8; ++i) {
            if (nd.childIdx[i] < 0) continue;
            const NodeDesc& cn = cloud_->node(nd.childIdx[i]);
            if (inFrustum(cn.bmin, cn.bmax, frustumPlanes)) {
                kids[nk++] = nd.childIdx[i];
                kidsPts += static_cast<int64_t>(cn.pointCount);
            }
        }
        if (nk == 0) continue;                 // no visible children → keep parent

        // Budget test: swapping the parent's subsample for its children.
        if (used - static_cast<int64_t>(nd.pointCount) + kidsPts > budget)
            continue;                          // can't afford → keep parent coarse

        // Commit the refinement.
        chosen.erase(it.idx);
        used += kidsPts - static_cast<int64_t>(nd.pointCount);
        for (int j = 0; j < nk; ++j) {
            const NodeDesc& cn = cloud_->node(kids[j]);
            chosen.insert(kids[j]);
            pq.push({ projectedDiamPx(cn.bmin, cn.bmax, camX, camY, camZ, focalPx),
                      kids[j] });
        }
    }

    wanted.assign(chosen.begin(), chosen.end());
}

// ── Geometry helpers ─────────────────────────────────────────────────────────

float LodManager::projectedDiamPx(const float* bmin, const float* bmax,
                                    double cx, double cy, double cz,
                                    double focalPx) const
{
    float dx = bmax[0]-bmin[0], dy = bmax[1]-bmin[1], dz = bmax[2]-bmin[2];
    float r  = std::sqrt(dx*dx + dy*dy + dz*dz) * 0.5f;

    float bcx = (bmin[0]+bmax[0]) * 0.5f;
    float bcy = (bmin[1]+bmax[1]) * 0.5f;
    float bcz = (bmin[2]+bmax[2]) * 0.5f;
    float d = std::sqrt(static_cast<float>(
        (bcx-cx)*(bcx-cx) + (bcy-cy)*(bcy-cy) + (bcz-cz)*(bcz-cz)));

    if (d < 1e-6f) return 1e6f;
    return (r / d) * static_cast<float>(focalPx) * 2.0f;
}

bool LodManager::inFrustum(const float* bmin, const float* bmax,
                             const double planes[24])
{
    // Expand the bbox by 1 % of its longest edge before testing.
    // Eliminates precision-induced false culling of nodes near the frustum
    // boundary (right / top planes are the most susceptible).  The expansion
    // is relative so it scales correctly from synthetic demos to large UTM clouds.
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

// ── Single-actor cloud rebuild ────────────────────────────────────────────────
//
//   Merges all `nodes` from the raw cache into a single vtkPolyData.
//   Uses a poly-vertex cell (one cell, N point IDs) instead of N single-point
//   cells to minimize cell-array overhead.
//
//   When a PointMask is active, hidden points are skipped and labeled points
//   are rendered with the label colour instead of the original RGB.
//   Two passes are needed: the first counts visible points (metadata in RAM,
//   no extra I/O), the second fills the VTK arrays.

void LodManager::rebuildCloud(const std::vector<int>& nodes)
{
    static constexpr size_t kMaxRebuildPts = 10'000'000;

    // ── Pass A: count visible (non-hidden) points and build `safe` list ───────
    size_t total = 0;
    std::vector<int> safe;
    safe.reserve(nodes.size());

    for (int idx : nodes) {
        auto it = cache_.find(idx);
        if (it == cache_.end()) continue;

        size_t n = it->second->size();

        if (pointMask_ && pointMask_->nodeHasFlags(idx)) {
            size_t vis = 0;
            for (uint32_t j = 0; j < static_cast<uint32_t>(n); ++j)
                if (!(pointMask_->getFlag(idx, j) & kFlagHidden)) ++vis;
            n = vis;
        }

        if (total + n > kMaxRebuildPts) break;
        safe.push_back(idx);
        total += n;
    }
    if (total == 0) return;

    const vtkIdType vn = static_cast<vtkIdType>(total);

    // ── Allocate VTK arrays ───────────────────────────────────────────────────
    auto coordArr = vtkSmartPointer<vtkFloatArray>::New();
    coordArr->SetNumberOfComponents(3);
    coordArr->SetNumberOfTuples(vn);
    float* cp = coordArr->GetPointer(0);

    auto colArr = vtkSmartPointer<vtkUnsignedCharArray>::New();
    colArr->SetNumberOfComponents(3);
    colArr->SetName("Colors");
    colArr->SetNumberOfTuples(vn);
    unsigned char* rp = colArr->GetPointer(0);

    // ── Pass B: fill arrays, honouring mask and colour mode ───────────────────
    const bool densMode = (colorMode_ == ColorMode::Density && densityMap_);

    for (int idx : safe) {
        const auto& pts     = *cache_.at(idx);
        const bool hasMask  = pointMask_ && pointMask_->nodeHasFlags(idx);

        // Per-node density colour (used when per-point data not yet available).
        std::array<uint8_t,3> nodeCol{};
        const std::vector<float>* ppd = nullptr;
        if (densMode) {
            ppd     = densityMap_->pointDensities(idx);
            nodeCol = densityMap_->colorize(densityMap_->densityForNode(idx));
        }

        for (size_t j = 0; j < pts.size(); ++j) {
            uint8_t flag = hasMask
                           ? pointMask_->getFlag(idx, static_cast<uint32_t>(j))
                           : 0u;

            if (flag & kFlagHidden) continue;

            const Point3f& p = pts[j];
            *cp++ = p.x; *cp++ = p.y; *cp++ = p.z;

            if (flag & kFlagHasLabel) {
                // Label colour overrides everything else.
                const LabelDef& ld = pointMask_->label(flagLabelId(flag));
                *rp++ = ld.r; *rp++ = ld.g; *rp++ = ld.b;
            } else if (densMode) {
                std::array<uint8_t,3> col = ppd
                    ? densityMap_->colorize((*ppd)[j])
                    : nodeCol;
                *rp++ = col[0]; *rp++ = col[1]; *rp++ = col[2];
            } else {
                *rp++ = p.r; *rp++ = p.g; *rp++ = p.b;
            }
        }
    }

    // ── vtkPoints (zero-copy hand-off) ────────────────────────────────────────
    auto vpts = vtkSmartPointer<vtkPoints>::New();
    vpts->SetData(coordArr);

    // ── Single poly-vertex cell: offsets=[0,N], connectivity=[0..N-1] ─────────
    auto conn = vtkSmartPointer<vtkIdTypeArray>::New();
    conn->SetNumberOfTuples(vn);
    std::iota(conn->GetPointer(0), conn->GetPointer(0) + vn, vtkIdType(0));

    auto offsets = vtkSmartPointer<vtkIdTypeArray>::New();
    offsets->SetNumberOfTuples(2);
    offsets->SetValue(0, 0);
    offsets->SetValue(1, vn);

    auto verts = vtkSmartPointer<vtkCellArray>::New();
    verts->SetData(offsets, conn);

    auto poly = vtkSmartPointer<vtkPolyData>::New();
    poly->SetPoints(vpts);
    poly->SetVerts(verts);
    poly->GetPointData()->SetScalars(colArr);

    mapper_->SetInputData(poly);
}

// ── PointMask support ─────────────────────────────────────────────────────────

void LodManager::setPointMask(PointMask* mask)
{
    pointMask_ = mask;
    lastRendered_.clear();   // force rebuild on next updateScene()
}

void LodManager::maskChanged()
{
    lastRendered_.clear();   // force rebuild on next updateScene()
}

// ── Top-level synchronous preload ────────────────────────────────────────────
//
//   Loads octree levels 0..maxLevel on the calling thread.
//   With mmap each loadNodeData is just a memcpy from the OS page cache, so
//   this completes in a few milliseconds even for level 2 (~8 MB).
//   After this call the first updateScene() has full coarse coverage to show.

void LodManager::preloadTopLevels(int maxLevel)
{
    std::vector<int> frontier = {0};
    std::vector<int> next;
    for (int lv = 0; lv <= maxLevel && !frontier.empty(); ++lv) {
        next.clear();
        for (int idx : frontier) {
            if (!cache_.count(idx)) {
                auto data = std::make_shared<std::vector<Point3f>>();
                if (cloud_->loadNodeData(idx, *data) && !data->empty()) {
                    cache_[idx] = data;
                    ready_.insert(idx);
                }
            }
            const NodeDesc& nd = cloud_->node(idx);
            for (int i = 0; i < 8; ++i)
                if (nd.childIdx[i] >= 0)
                    next.push_back(nd.childIdx[i]);
        }
        frontier = std::move(next);
    }
}

// ── Async node loading ────────────────────────────────────────────────────────

void LodManager::enqueueLoad(int nodeIdx)
{
    // Throttle: don't flood the thread pool. Nodes skipped here are re-enqueued
    // on the next updateScene() call triggered by onBatchTimeout().
    if (static_cast<int>(loading_.size()) >= kMaxConcurrent) return;

    loading_.insert(nodeIdx);
    OocCloud*   cloud = cloud_;
    // Capture current density map only if density mode is active; leaf nodes
    // compute per-point densities in the same background thread as the load.
    DensityMap* dm = (colorMode_ == ColorMode::Density) ? densityMap_ : nullptr;

    using DataPtr = std::shared_ptr<std::vector<Point3f>>;
    auto* w = new QFutureWatcher<DataPtr>(this);

    connect(w, &QFutureWatcher<DataPtr>::finished,
            this, [this, nodeIdx, w]() {
                DataPtr data = w->result();
                w->deleteLater();
                onNodeReady(nodeIdx, data);
            });

    w->setFuture(QtConcurrent::run([cloud, nodeIdx, dm]() -> DataPtr {
        auto data = std::make_shared<std::vector<Point3f>>();
        cloud->loadNodeData(nodeIdx, *data);
        // For leaf nodes in density mode: compute per-point density while still
        // on the background thread so the main thread is never blocked.
        if (dm && !data->empty() && cloud->node(nodeIdx).childMask == 0) {
            const NodeDesc& nd = cloud->node(nodeIdx);
            dm->computeLeafPoints(nodeIdx, data->data(),
                                   static_cast<uint32_t>(data->size()),
                                   nd.bmin, nd.bmax);
        }
        return data;
    }));
}

void LodManager::onNodeReady(int nodeIdx,
                              std::shared_ptr<std::vector<Point3f>> data)
{
    loading_.erase(nodeIdx);
    if (!data || data->empty()) return;
    cache_[nodeIdx] = data;
    ready_.insert(nodeIdx);
    // Don't rebuild immediately: start/restart the batch timer so that all nodes
    // completing within the same 16ms window share a single rebuild + render.
    if (!batchTimer_->isActive())
        batchTimer_->start();
}

void LodManager::onBatchTimeout()
{
    updateScene();
    renderer_->GetRenderWindow()->Render();
}

// ── Color mode ───────────────────────────────────────────────────────────────
//
//   When switching to Density mode, leaf nodes already in cache must have their
//   per-point densities computed.  We do this in a single background task so the
//   main thread is never blocked.  When the task finishes, a forced rebuild picks
//   up the new per-point data.

void LodManager::setColorMode(ColorMode m, DensityMap* dm)
{
    colorMode_  = m;
    densityMap_ = dm;
    lastRendered_.clear();

    if (m != ColorMode::Density || !dm) return;

    // Collect cached leaf nodes that don't have per-point data yet.
    using Job = std::pair<int, std::shared_ptr<std::vector<Point3f>>>;
    std::vector<Job> jobs;
    for (auto& [nodeIdx, data] : cache_) {
        if (cloud_->node(nodeIdx).childMask == 0 && !dm->pointDensities(nodeIdx))
            jobs.emplace_back(nodeIdx, data);   // shared_ptr keeps data alive
    }
    if (jobs.empty()) return;

    DensityMap* dmPtr = dm;
    OocCloud*   cloud = cloud_;   // outlives the background task (see openCloud)
    auto* w = new QFutureWatcher<void>(this);
    connect(w, &QFutureWatcher<void>::finished, this, [this, w]() {
        w->deleteLater();
        lastRendered_.clear();
        updateScene();
        renderer_->GetRenderWindow()->Render();
    });
    w->setFuture(QtConcurrent::run([jobs = std::move(jobs), dmPtr, cloud]() {
        for (auto& [nodeIdx, data] : jobs) {
            const NodeDesc& nd = cloud->node(nodeIdx);
            dmPtr->computeLeafPoints(nodeIdx, data->data(),
                                      static_cast<uint32_t>(data->size()),
                                      nd.bmin, nd.bmax);
        }
    }));
}

// ── Data access (for lasso highlight in MainWindow) ──────────────────────────

const Point3f* LodManager::getNodeData(int nodeIdx, uint32_t& countOut) const
{
    auto it = cache_.find(nodeIdx);
    if (it == cache_.end()) { countOut = 0; return nullptr; }
    countOut = static_cast<uint32_t>(it->second->size());
    return it->second->data();
}
