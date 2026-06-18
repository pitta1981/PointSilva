#include "LassoSelector.h"
#include <vtkCamera.h>
#include <vtkMatrix4x4.h>
#include <vtkNew.h>
#include <QtConcurrent/QtConcurrent>
#include <QFutureWatcher>
#include <cmath>
#include <functional>

LassoSelector::LassoSelector(OocCloud* cloud, QObject* parent)
    : QObject(parent), cloud_(cloud) {}

// ── startSelection ────────────────────────────────────────────────────────────

void LassoSelector::startSelection(
    const std::vector<std::array<int,2>>& polygon,
    vtkCamera* camera,
    int W, int H)
{
    if (running_ || polygon.size() < 3) return;
    running_ = true;

    double aspect = (H > 0) ? static_cast<double>(W) / H : 1.0;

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

    OocCloud* cloud = cloud_;
    QPointer<LassoSelector> self(this);

    using Result = SelectionResult;
    auto* watcher = new QFutureWatcher<Result>(this);

    connect(watcher, &QFutureWatcher<Result>::finished, this,
            [this, self, watcher]() {
                if (self) {
                    running_ = false;
                    emit selectionComplete(watcher->result());
                }
                watcher->deleteLater();
            });

    watcher->setFuture(QtConcurrent::run(
        [cloud, polygon, mvpVec, W, H]() -> Result
    {
        const double* mvp = mvpVec.data();
        Result result;

        std::function<void(int)> traverse = [&](int nodeIdx) {
            const NodeDesc& nd = cloud->node(nodeIdx);
            if (!bboxMightOverlapLasso(nd.bmin, nd.bmax, mvp, W, H, polygon))
                return;
            std::vector<Point3f> pts;
            cloud->loadNodeData(nodeIdx, pts);
            std::vector<uint32_t> selected;
            selected.reserve(pts.size() / 16);
            for (uint32_t i = 0; i < static_cast<uint32_t>(pts.size()); ++i) {
                double sx, sy;
                project(pts[i].x, pts[i].y, pts[i].z, mvp, W, H, sx, sy);
                if (sx < 0 || sx >= W || sy < 0 || sy >= H) continue;
                if (pip(static_cast<float>(sx), static_cast<float>(sy), polygon))
                    selected.push_back(i);
            }
            if (!selected.empty()) {
                result.byNode[nodeIdx] = std::move(selected);
                result.totalSelected  += selected.size();
            }
            for (int c = 0; c < 8; ++c)
                if (nd.childIdx[c] >= 0)
                    traverse(nd.childIdx[c]);
        };

        traverse(0);
        return result;
    }));
}

// ── project ──────────────────────────────────────────────────────────────────
//   Transforms a world-space point into VTK display coords (y from bottom).

void LassoSelector::project(double x, double y, double z,
                              const double mvp[16], int W, int H,
                              double& sx, double& sy)
{
    double p[4] = {x, y, z, 1.0};
    double clip[4] = {0, 0, 0, 0};
    for (int row = 0; row < 4; ++row)
        for (int col = 0; col < 4; ++col)
            clip[row] += mvp[row*4 + col] * p[col];

    if (clip[3] <= 0.0) { sx = -1; sy = -1; return; }

    double ndcx = clip[0] / clip[3];
    double ndcy = clip[1] / clip[3];

    sx = (ndcx + 1.0) * 0.5 * W;
    sy = (ndcy + 1.0) * 0.5 * H;   // y from bottom, matching VTK display coords
}

// ── bboxMightOverlapLasso ─────────────────────────────────────────────────────
//   Projects the 8 AABB corners; tests their screen bbox against the polygon
//   bbox. Conservative: false positives OK, false negatives not.

bool LassoSelector::bboxMightOverlapLasso(
    const float* bmin, const float* bmax,
    const double mvp[16], int W, int H,
    const std::vector<std::array<int,2>>& poly)
{
    const float corners[8][3] = {
        {bmin[0],bmin[1],bmin[2]}, {bmax[0],bmin[1],bmin[2]},
        {bmin[0],bmax[1],bmin[2]}, {bmax[0],bmax[1],bmin[2]},
        {bmin[0],bmin[1],bmax[2]}, {bmax[0],bmin[1],bmax[2]},
        {bmin[0],bmax[1],bmax[2]}, {bmax[0],bmax[1],bmax[2]},
    };

    double pxmin = W, pxmax = -1, pymin = H, pymax = -1;
    for (auto& c : corners) {
        double p[4] = {c[0], c[1], c[2], 1.0};
        double w = mvp[12]*p[0] + mvp[13]*p[1] + mvp[14]*p[2] + mvp[15];
        if (w <= 0.0) return true;  // straddles near plane — keep as candidate
        double sx, sy;
        project(c[0], c[1], c[2], mvp, W, H, sx, sy);
        pxmin = std::min(pxmin, sx); pxmax = std::max(pxmax, sx);
        pymin = std::min(pymin, sy); pymax = std::max(pymax, sy);
    }

    double lxmin = W, lxmax = -1, lymin = H, lymax = -1;
    for (auto& p : poly) {
        lxmin = std::min(lxmin, (double)p[0]); lxmax = std::max(lxmax, (double)p[0]);
        lymin = std::min(lymin, (double)p[1]); lymax = std::max(lymax, (double)p[1]);
    }

    return !(pxmax < lxmin || pxmin > lxmax || pymax < lymin || pymin > lymax);
}

// ── pip — ray-casting point-in-polygon ───────────────────────────────────────

bool LassoSelector::pip(float px, float py,
                         const std::vector<std::array<int,2>>& poly)
{
    int  n      = static_cast<int>(poly.size());
    bool inside = false;
    for (int i = 0, j = n - 1; i < n; j = i++) {
        float xi = static_cast<float>(poly[i][0]);
        float yi = static_cast<float>(poly[i][1]);
        float xj = static_cast<float>(poly[j][0]);
        float yj = static_cast<float>(poly[j][1]);
        if (((yi > py) != (yj > py)) &&
            (px < (xj - xi) * (py - yi) / (yj - yi) + xi))
            inside = !inside;
    }
    return inside;
}
