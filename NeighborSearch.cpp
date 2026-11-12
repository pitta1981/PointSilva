#include "NeighborSearch.h"
#include <QtConcurrent/QtConcurrent>
#include <QFutureWatcher>
#include <queue>
#include <vector>
#include <cmath>
#include <algorithm>

NeighborSearch::NeighborSearch(ICloudSource* cloud, QObject* parent)
    : QObject(parent), cloud_(cloud) {}

// ── aabbMinDistSq ─────────────────────────────────────────────────────────────
// Squared distance from (x,y,z) to the nearest point of AABB [bmin,bmax].
// Zero when the query point is inside (or on) the box. Because a child node's
// AABB is always contained in its parent's, this value is monotonically
// non-decreasing along any root-to-leaf path — the property both queries
// below rely on to prune whole subtrees safely.

static float aabbMinDistSq(const float* bmin, const float* bmax,
                            float x, float y, float z)
{
    const float dx = std::max({bmin[0] - x, 0.f, x - bmax[0]});
    const float dy = std::max({bmin[1] - y, 0.f, y - bmax[1]});
    const float dz = std::max({bmin[2] - z, 0.f, z - bmax[2]});
    return dx*dx + dy*dy + dz*dz;
}

// ── nodeOwnPoints ─────────────────────────────────────────────────────────────
// Zero-copy view when the file is mmap'd, else loads into `fallback` and
// returns its data pointer. Mirrors the pattern used by LassoSelector.

static const Point3f* nodeOwnPoints(const ICloudSource* cloud, int nodeIdx,
                                    std::vector<Point3f>& fallback)
{
    const Point3f* raw = cloud->nodeDataView(nodeIdx);
    if (raw) return raw;
    cloud->loadNodeData(nodeIdx, fallback);
    return fallback.data();
}

// ── findKNearest ──────────────────────────────────────────────────────────────
//
//   Best-first branch-and-bound over the octree:
//     - a min-priority-queue of (minDist2-to-query, nodeIdx) drives traversal
//       order, always visiting the closest-possible node next;
//     - a bounded max-heap of the K best points found so far gives an
//       instantaneous "worst accepted distance" cutoff;
//     - once the popped node's own minDist2 exceeds that cutoff, EVERY node
//       still queued is at least as far (priority-queue pop order), so the
//       search can stop immediately instead of draining the queue.
//
//   Each node's own point block (leaf payload or internal-node subsample) is
//   tested exactly once, same as LassoSelector/PlaneSelector — every point in
//   the cloud belongs to exactly one node, so the full dataset is covered
//   regardless of what LodManager currently has loaded/visible.

void NeighborSearch::findKNearest(float x, float y, float z, int k)
{
    if (running_ || k <= 0 || !cloud_ || cloud_->nodeCount() == 0) return;
    running_ = true;

    ICloudSource* cloud = cloud_;
    QPointer<NeighborSearch> self(this);

    auto* watcher = new QFutureWatcher<NeighborResult>(this);
    connect(watcher, &QFutureWatcher<NeighborResult>::finished, this,
            [this, self, watcher]() {
                if (self) {
                    running_ = false;
                    emit queryComplete(watcher->future().takeResult());
                }
                watcher->deleteLater();
            });

    watcher->setFuture(QtConcurrent::run(
        [cloud, x, y, z, k]() -> NeighborResult
    {
        struct NodeCand { float minDist2; int nodeIdx; };
        struct NodeCandCmp {
            bool operator()(const NodeCand& a, const NodeCand& b) const {
                return a.minDist2 > b.minDist2;   // min-heap: closest node first
            }
        };
        struct PointCand { float dist2; Point3f pt; };
        struct PointCandCmp {
            bool operator()(const PointCand& a, const PointCand& b) const {
                return a.dist2 < b.dist2;   // max-heap: farthest accepted point on top
            }
        };

        std::priority_queue<NodeCand, std::vector<NodeCand>, NodeCandCmp> pq;
        std::priority_queue<PointCand, std::vector<PointCand>, PointCandCmp> best;

        const NodeDesc& root = cloud->node(0);
        pq.push({aabbMinDistSq(root.bmin, root.bmax, x, y, z), 0});

        while (!pq.empty()) {
            const NodeCand cur = pq.top(); pq.pop();

            if (static_cast<int>(best.size()) >= k && cur.minDist2 > best.top().dist2)
                break;   // nothing left in the queue can improve on the K-th best

            const NodeDesc& nd = cloud->node(cur.nodeIdx);

            const uint32_t cnt = cloud->nodeDataCount(cur.nodeIdx);
            if (cnt > 0) {
                std::vector<Point3f> fallback;
                const Point3f* pts = nodeOwnPoints(cloud, cur.nodeIdx, fallback);
                for (uint32_t i = 0; i < cnt; ++i) {
                    const float dx = pts[i].x - x, dy = pts[i].y - y, dz = pts[i].z - z;
                    const float d2 = dx*dx + dy*dy + dz*dz;
                    if (static_cast<int>(best.size()) < k) {
                        best.push({d2, pts[i]});
                    } else if (d2 < best.top().dist2) {
                        best.pop();
                        best.push({d2, pts[i]});
                    }
                }
            }

            for (int c = 0; c < 8; ++c) {
                const int ci = nd.childIdx[c];
                if (ci < 0) continue;
                const NodeDesc& child = cloud->node(ci);
                const float d2 = aabbMinDistSq(child.bmin, child.bmax, x, y, z);
                if (static_cast<int>(best.size()) >= k && d2 > best.top().dist2)
                    continue;   // child bound already worse than K-th best: prune
                pq.push({d2, ci});
            }
        }

        // Drain the max-heap (farthest-first) into ascending order.
        std::vector<PointCand> ordered;
        ordered.reserve(best.size());
        while (!best.empty()) { ordered.push_back(best.top()); best.pop(); }
        std::reverse(ordered.begin(), ordered.end());

        NeighborResult out;
        out.points.reserve(ordered.size());
        out.distances.reserve(ordered.size());
        for (const auto& c : ordered) {
            out.points.push_back(c.pt);
            out.distances.push_back(std::sqrt(c.dist2));
        }
        return out;
    }));
}

// ── findInRadius ──────────────────────────────────────────────────────────────
//
//   Plain DFS with AABB pruning: a subtree is skipped entirely once the
//   minimum distance from its bounding box to the query point exceeds
//   `radius` (safe because every descendant's AABB is contained in its
//   ancestor's — see aabbMinDistSq).

namespace {
struct RadiusHit { Point3f pt; float dist; };
}

static void collectInRadius(const ICloudSource* cloud, int nodeIdx,
                            float x, float y, float z, float r2,
                            std::vector<RadiusHit>& hits)
{
    const NodeDesc& nd = cloud->node(nodeIdx);
    if (aabbMinDistSq(nd.bmin, nd.bmax, x, y, z) > r2) return;

    const uint32_t cnt = cloud->nodeDataCount(nodeIdx);
    if (cnt > 0) {
        std::vector<Point3f> fallback;
        const Point3f* pts = nodeOwnPoints(cloud, nodeIdx, fallback);
        for (uint32_t i = 0; i < cnt; ++i) {
            const float dx = pts[i].x - x, dy = pts[i].y - y, dz = pts[i].z - z;
            const float d2 = dx*dx + dy*dy + dz*dz;
            if (d2 <= r2)
                hits.push_back({pts[i], std::sqrt(d2)});
        }
    }

    for (int c = 0; c < 8; ++c)
        if (nd.childIdx[c] >= 0)
            collectInRadius(cloud, nd.childIdx[c], x, y, z, r2, hits);
}

void NeighborSearch::findInRadius(float x, float y, float z, float radius)
{
    if (running_ || radius <= 0.f || !cloud_ || cloud_->nodeCount() == 0) return;
    running_ = true;

    ICloudSource* cloud = cloud_;
    QPointer<NeighborSearch> self(this);

    auto* watcher = new QFutureWatcher<NeighborResult>(this);
    connect(watcher, &QFutureWatcher<NeighborResult>::finished, this,
            [this, self, watcher]() {
                if (self) {
                    running_ = false;
                    emit queryComplete(watcher->future().takeResult());
                }
                watcher->deleteLater();
            });

    watcher->setFuture(QtConcurrent::run(
        [cloud, x, y, z, radius]() -> NeighborResult
    {
        std::vector<RadiusHit> hits;
        collectInRadius(cloud, 0, x, y, z, radius * radius, hits);
        std::sort(hits.begin(), hits.end(),
                  [](const RadiusHit& a, const RadiusHit& b) { return a.dist < b.dist; });

        NeighborResult out;
        out.points.reserve(hits.size());
        out.distances.reserve(hits.size());
        for (const auto& h : hits) {
            out.points.push_back(h.pt);
            out.distances.push_back(h.dist);
        }
        return out;
    }));
}
