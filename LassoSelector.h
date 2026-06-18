#pragma once
#include "OocCloud.h"
#include <QObject>
#include <QPointer>
#include <vector>
#include <array>
#include <unordered_map>
#include <cstdint>
#include <memory>

class vtkCamera;

// ── SelectionResult ───────────────────────────────────────────────────────────
//   Returned asynchronously after a lasso query across the FULL octree.
//   byNode maps nodeIdx → local point indices within that node's data block.
struct SelectionResult {
    uint64_t totalSelected = 0;
    std::unordered_map<int, std::vector<uint32_t>> byNode;
};

// ── LassoSelector ─────────────────────────────────────────────────────────────
//   Out-of-core polygon selection.
//
//   Key property: the traversal covers ALL octree nodes, not just the ones
//   currently rendered. Points from invisible/unloaded nodes are still tested
//   by reading their data blocks from disk as the traversal proceeds.
//
//   The node METADATA (NodeDesc array) is tiny (a few MB even for 500M pts)
//   and always in RAM, so the tree walk itself is cheap. Only the DATA blocks
//   of candidate nodes are loaded on demand during the query.
class LassoSelector : public QObject
{
    Q_OBJECT
public:
    explicit LassoSelector(OocCloud* cloud, QObject* parent = nullptr);

    // Launch an asynchronous selection.
    // polygon: screen-space vertices in VTK display coords (y from bottom-left).
    // camera/viewport: used once to snapshot the MVP matrix (thread-safe).
    void startSelection(const std::vector<std::array<int,2>>& polygon,
                        vtkCamera* camera,
                        int viewportW, int viewportH);

    bool isRunning() const { return running_; }

signals:
    void selectionComplete(SelectionResult result);

private:
    // Project world point → screen (y from bottom, VTK display coords).
    // Returns false (sx=sy=-1) if the point is behind the camera.
    static void project(double x, double y, double z,
                        const double mvp[16], int W, int H,
                        double& sx, double& sy);

    // Conservative AABB test: would any part of this node's bbox project
    // into the screen region covered by the lasso polygon?
    // Implemented as an AABB–AABB overlap of the projected bbox with the
    // polygon's bounding box (fast; no false negatives).
    static bool bboxMightOverlapLasso(const float* bmin, const float* bmax,
                                      const double mvp[16], int W, int H,
                                      const std::vector<std::array<int,2>>& poly);

    // Ray-casting point-in-polygon (screen space, 2D).
    static bool pip(float px, float py,
                    const std::vector<std::array<int,2>>& poly);

    OocCloud* cloud_;
    bool      running_ = false;
};
