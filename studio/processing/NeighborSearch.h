#pragma once
#include "ICloudSource.h"
#include <QObject>
#include <QPointer>
#include <vector>

// ── NeighborResult ────────────────────────────────────────────────────────────
//   points[i]/distances[i] is the i-th match, sorted by ascending distance
//   from the query point. Coordinates are already resolved (no node/index
//   bookkeeping needed downstream) because the search reads point data itself
//   while walking the octree.
struct NeighborResult {
    std::vector<Point3f> points;
    std::vector<float>   distances;   // Euclidean distance to the query point
};

// ── NeighborSearch ────────────────────────────────────────────────────────────
//   Out-of-core K-nearest-neighbours and radius queries against the FULL
//   octree (every point ever written to the .ooc file), not just the nodes
//   currently rendered by LodManager.
//
//   Both queries rely on the same invariant as LassoSelector/PlaneSelector:
//   each point belongs to EXACTLY ONE node, so a traversal that visits every
//   un-pruned node's own point block sees every point exactly once.
//
//   Pruning uses the squared min-distance from the query point to a node's
//   AABB. Since a child's AABB is always contained in its parent's, that
//   min-distance is monotonically non-decreasing along any root-to-leaf path,
//   so subtrees can be safely skipped once their bound rules them out.
class NeighborSearch : public QObject
{
    Q_OBJECT
public:
    explicit NeighborSearch(ICloudSource* cloud, QObject* parent = nullptr);

    // Async: K nearest points to (x,y,z), best-first branch-and-bound search.
    void findKNearest(float x, float y, float z, int k);

    // Async: all points within `radius` of (x,y,z).
    void findInRadius(float x, float y, float z, float radius);

    bool isRunning() const { return running_; }

signals:
    void queryComplete(NeighborResult result);

private:
    ICloudSource* cloud_;
    bool      running_ = false;
};
