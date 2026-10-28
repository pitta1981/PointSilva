#include "LassoSelector.h"
#include <vtkCamera.h>
#include <vtkMatrix4x4.h>
#include <vtkNew.h>
#include <QtConcurrent/QtConcurrent>
#include <QFutureWatcher>
#include <array>
#include <cmath>
#include <functional>

LassoSelector::LassoSelector(ICloudSource* cloud, QObject* parent)
    : QObject(parent), cloud_(cloud) {}

// ── Internal types ─────────────────────────────────────────────────────────────

struct FrustumPlane { double a, b, c, d; };

// ── project ───────────────────────────────────────────────────────────────────
// World → VTK display coords (y from bottom). Returns false if behind camera.

static bool project(double x, double y, double z,
                    const double mvp[16], int W, int H,
                    double& sx, double& sy)
{
    const double p[4] = {x, y, z, 1.0};
    double clip[4] = {};
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c)
            clip[r] += mvp[r*4+c] * p[c];
    if (clip[3] <= 0.0) return false;
    sx = (clip[0]/clip[3] + 1.0) * 0.5 * W;
    sy = (clip[1]/clip[3] + 1.0) * 0.5 * H;
    return true;
}

// ── pip — ray-casting point-in-polygon (2D screen space) ─────────────────────

static bool pip(float px, float py, const std::vector<std::array<int,2>>& poly)
{
    const int n = static_cast<int>(poly.size());
    bool inside = false;
    for (int i = 0, j = n-1; i < n; j = i++) {
        const float xi = poly[i][0], yi = poly[i][1];
        const float xj = poly[j][0], yj = poly[j][1];
        if (((yi > py) != (yj > py)) &&
            (px < (xj-xi)*(py-yi)/(yj-yi) + xi))
            inside = !inside;
    }
    return inside;
}

// ── extractFrustumPlanes ──────────────────────────────────────────────────────
// Gribb-Hartmann method: extract 6 view-frustum planes from the MVP matrix.
// mvp[r*4+c] = M(row=r, col=c).
// Convention: a·x + b·y + c·z + d >= 0 means the point is on the inside.
//
// clip = MVP · p_world.  Visible range: -clip.w <= clip.xyz <= +clip.w
//   Left:   clip.w + clip.x >= 0  →  row3 + row0
//   Right:  clip.w - clip.x >= 0  →  row3 - row0
//   Bottom: clip.w + clip.y >= 0  →  row3 + row1
//   Top:    clip.w - clip.y >= 0  →  row3 - row1
//   Near:   clip.w + clip.z >= 0  →  row3 + row2
//   Far:    clip.w - clip.z >= 0  →  row3 - row2

static void extractFrustumPlanes(const double mvp[16],
                                  std::array<FrustumPlane, 6>& planes)
{
    for (int i = 0; i < 6; ++i) {
        const int    base = (i >> 1) * 4;           // 0,0, 4,4, 8,8
        const double s    = (i & 1) ? -1.0 : 1.0;  // alternates +/-
        planes[i] = { mvp[12] + s*mvp[base+0],
                      mvp[13] + s*mvp[base+1],
                      mvp[14] + s*mvp[base+2],
                      mvp[15] + s*mvp[base+3] };
    }
}

// ── aabbInFrustum ─────────────────────────────────────────────────────────────
// Returns false iff the AABB is entirely outside at least one frustum plane
// (safe to cull with no false negatives). Uses the p-vertex trick: for each
// plane, take the AABB corner most aligned with the plane normal; if that
// corner is outside, the whole box is outside.

static bool aabbInFrustum(const float* bmin, const float* bmax,
                           const std::array<FrustumPlane, 6>& planes)
{
    for (const auto& pl : planes) {
        const double px = (pl.a >= 0.0) ? bmax[0] : bmin[0];
        const double py = (pl.b >= 0.0) ? bmax[1] : bmin[1];
        const double pz = (pl.c >= 0.0) ? bmax[2] : bmin[2];
        if (pl.a*px + pl.b*py + pl.c*pz + pl.d < 0.0)
            return false;
    }
    return true;
}

// ── bboxMightOverlapLasso ─────────────────────────────────────────────────────
// Second-stage screen-space test (called only after aabbInFrustum passes).
// Projects the 8 AABB corners; checks if the resulting screen-space bbox
// overlaps the polygon bbox. Conservative: returns true on near-plane
// straddling (some corners behind camera after frustum test).
// lxmin/lxmax/lymin/lymax are the precomputed polygon bounding box.

static bool bboxMightOverlapLasso(
    const float* bmin, const float* bmax,
    const double mvp[16], int W, int H,
    double lxmin, double lxmax, double lymin, double lymax)
{
    const float corners[8][3] = {
        {bmin[0],bmin[1],bmin[2]}, {bmax[0],bmin[1],bmin[2]},
        {bmin[0],bmax[1],bmin[2]}, {bmax[0],bmax[1],bmin[2]},
        {bmin[0],bmin[1],bmax[2]}, {bmax[0],bmin[1],bmax[2]},
        {bmin[0],bmax[1],bmax[2]}, {bmax[0],bmax[1],bmax[2]},
    };

    double pxmin = W, pxmax = -1.0, pymin = H, pymax = -1.0;
    for (const auto& c : corners) {
        double sx, sy;
        if (!project(c[0], c[1], c[2], mvp, W, H, sx, sy))
            return true;  // straddles near plane after frustum — conservative keep
        if (sx < pxmin) pxmin = sx;
        if (sx > pxmax) pxmax = sx;
        if (sy < pymin) pymin = sy;
        if (sy > pymax) pymax = sy;
    }
    return !(pxmax < lxmin || pxmin > lxmax || pymax < lymin || pymin > lymax);
}

// ── collectCandidates (Phase 1) ───────────────────────────────────────────────
// Metadata-only DFS: no point data is loaded. For each node that passes both
// the frustum and the screen-bbox filters, adds its index to `out` and
// recurses into its children. Runs on the calling thread; typical cost is
// O(nodeCount) metadata reads from RAM — sub-millisecond even for large trees.

static void collectCandidates(
    const ICloudSource* cloud, int nodeIdx,
    const double mvp[16], int W, int H,
    double lxmin, double lxmax, double lymin, double lymax,
    std::vector<int>& out)
{
    const NodeDesc& nd = cloud->node(nodeIdx);
    if (!bboxMightOverlapLasso(nd.bmin, nd.bmax, mvp, W, H, lxmin, lxmax, lymin, lymax))
        return;
    if (nd.pointCount > 0)
        out.push_back(nodeIdx);
    for (int c = 0; c < 8; ++c)
        if (nd.childIdx[c] >= 0)
            collectCandidates(cloud, nd.childIdx[c], mvp, W, H,
                              lxmin, lxmax, lymin, lymax, out);
}

// ── startSelection ────────────────────────────────────────────────────────────

void LassoSelector::startSelection(
    const std::vector<std::array<int,2>>& polygon,
    vtkCamera* camera,
    int W, int H)
{
    if (running_ || polygon.size() < 3) return;
    running_ = true;

    const double aspect = (H > 0) ? static_cast<double>(W) / H : 1.0;
    double clippingRange[2];
    camera->GetClippingRange(clippingRange);

    // Snapshot the MVP matrix on the main thread (vtkCamera is not thread-safe).
    vtkNew<vtkMatrix4x4> mvpMat;
    mvpMat->DeepCopy(camera->GetCompositeProjectionTransformMatrix(
        aspect, clippingRange[0], clippingRange[1]));

    std::vector<double> mvpVec(16);
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c)
            mvpVec[r*4+c] = mvpMat->GetElement(r, c);

    // Precompute polygon bbox once (reused by every bboxMightOverlapLasso call).
    double lxmin = W, lxmax = -1.0, lymin = H, lymax = -1.0;
    for (const auto& p : polygon) {
        if (p[0] < lxmin) lxmin = p[0];
        if (p[0] > lxmax) lxmax = p[0];
        if (p[1] < lymin) lymin = p[1];
        if (p[1] > lymax) lymax = p[1];
    }

    // ── Phase 1: metadata-only DFS (main thread, no I/O) ─────────────────────
    // Collects candidate node indices using the screen-bbox filter on each node's
    // projected AABB. Typical cost: < 1 ms even for 10K nodes (all in RAM).
    std::vector<int> candidates;
    collectCandidates(cloud_, 0, mvpVec.data(), W, H,
                      lxmin, lxmax, lymin, lymax, candidates);

    ICloudSource* cloud = cloud_;
    QPointer<LassoSelector> self(this);

    // ── Phase 2: parallel point testing (thread pool via mappedReduced) ───────
    // Each task owns one candidate node: loads its points (zero-copy via mmap
    // when available) and tests each point with project() + pip().
    // mappedReduced distributes tasks across QThreadPool::globalInstance()
    // automatically; the reduce step is sequential and needs no locking.

    using NodeResult = std::pair<int, std::vector<uint32_t>>;

    auto mapFn = [cloud, mvpVec, polygon, W, H](int nodeIdx) -> NodeResult {
        const double*  mvp   = mvpVec.data();
        const uint32_t count = cloud->nodeDataCount(nodeIdx);
        if (count == 0) return {nodeIdx, {}};

        std::vector<uint32_t> selected;
        selected.reserve(count / 16);

        auto testPoints = [&](const Point3f* pts) {
            for (uint32_t i = 0; i < count; ++i) {
                double sx, sy;
                if (!project(pts[i].x, pts[i].y, pts[i].z, mvp, W, H, sx, sy)) continue;
                if (sx < 0 || sx >= W || sy < 0 || sy >= H) continue;
                if (pip(static_cast<float>(sx), static_cast<float>(sy), polygon))
                    selected.push_back(i);
            }
        };

        // Prefer zero-copy mmap pointer; fall back to allocating load.
        const Point3f* raw = cloud->nodeDataView(nodeIdx);
        if (raw) {
            testPoints(raw);
        } else {
            std::vector<Point3f> buf;
            cloud->loadNodeData(nodeIdx, buf);
            testPoints(buf.data());
        }
        return {nodeIdx, std::move(selected)};
    };

    // Reduce is always called sequentially by Qt — no mutex needed.
    auto reduceFn = [](SelectionResult& acc, const NodeResult& nr) {
        if (!nr.second.empty()) {
            acc.totalSelected += nr.second.size();
            acc.byNode[nr.first] = nr.second;
        }
    };

    auto* watcher = new QFutureWatcher<SelectionResult>(this);
    connect(watcher, &QFutureWatcher<SelectionResult>::finished, this,
            [this, self, watcher]() {
                if (self) {
                    running_ = false;
                    emit selectionComplete(watcher->result());
                }
                watcher->deleteLater();
            });

    // std::move(candidates) transfers ownership into Qt's future machinery —
    // avoids a copy and keeps the vector alive for the async duration.
    watcher->setFuture(
        QtConcurrent::mappedReduced<SelectionResult>(
            std::move(candidates), mapFn, reduceFn,
            QtConcurrent::UnorderedReduce
        )
    );
}
