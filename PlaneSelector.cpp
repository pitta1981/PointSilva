#include "PlaneSelector.h"
#include <QtConcurrent/QtConcurrent>
#include <QFutureWatcher>
#include <cmath>
#include <algorithm>
#include <random>
#include <functional>
#include <unordered_set>

PlaneSelector::PlaneSelector(ICloudSource* cloud, QObject* parent)
    : QObject(parent), cloud_(cloud) {}

// ── startSelection ─────────────────────────────────────────────────────────────
//
//   Region-growing in three phases (all on a worker thread):
//
//   Phase 1 — Robust plane fit
//     RANSAC on the seed node's points (up to the file's leafMax, 50 000 by
//     default — see OocBuildParams; 100 iterations),
//     then PCA-refine on the RANSAC inliers → (normal, d).
//
//   Phase 2 — Seed node inliers
//     Collect points within `tolerance` of the fitted plane for the seed node
//     and add them to the result immediately.
//
//   Phase 3 — BFS expansion
//     Queue starts with the seed node.  For every selected node that passes the
//     inlier test, ALL nodes whose AABB gap to that selected node is ≤ adjacencyGap
//     are enqueued (if not yet visited).  A node that FAILS the inlier test is
//     visited and discarded — it does NOT propagate, acting as a spatial barrier.
//
//   Complexity: O(N_sel × N_total) AABB gap tests, where N_sel is the number of
//   selected (passing) nodes.  With N_total ≤ ~20 000 and typically N_sel << N_total,
//   this stays well below 1 second even for 500 M-point clouds.

void PlaneSelector::startSelection(float sx, float sy, float sz,
                                   float tolerance, float adjacencyGap)
{
    if (running_) return;
    running_ = true;

    int seedNode = findLeaf(sx, sy, sz);
    ICloudSource* cloud = cloud_;
    QPointer<PlaneSelector> self(this);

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
        [cloud, seedNode, sx, sy, sz, tolerance, adjacencyGap]() -> Result
    {
        const int N = cloud->nodeCount();
        Result result;

        // ── Phase 1: Fit the plane robustly from the seed node ────────────────
        std::vector<Point3f> seedPts;
        cloud->loadNodeData(seedNode, seedPts);

        float normal[3], d;
        if (!fitPlaneRobust(seedPts.data(), static_cast<uint32_t>(seedPts.size()),
                            tolerance, normal, d))
        {
            // Degenerate seed (< 3 pts or collinear): horizontal plane through seed.
            normal[0] = 0.f; normal[1] = 0.f; normal[2] = 1.f;
            d = sz;
        }

        // ── Phase 2: Collect seed node inliers ────────────────────────────────
        {
            std::vector<uint32_t> inliers;
            inliers.reserve(seedPts.size() / 4);
            for (uint32_t i = 0; i < static_cast<uint32_t>(seedPts.size()); ++i) {
                float dist = seedPts[i].x * normal[0]
                           + seedPts[i].y * normal[1]
                           + seedPts[i].z * normal[2] - d;
                if (std::abs(dist) <= tolerance)
                    inliers.push_back(i);
            }
            if (!inliers.empty()) {
                result.totalSelected  += inliers.size();
                result.byNode[seedNode] = std::move(inliers);
            }
        }

        // ── Phase 3: BFS region growing ───────────────────────────────────────
        //
        //   inQueue[j] = true means j has been scheduled or processed; we never
        //   put the same node in the queue twice.
        //   Only nodes that PASS the inlier test generate neighbor expansions.
        //
        const float adjGapSqThresh = adjacencyGap * adjacencyGap;
        const float minInlierRatio = 0.05f;   // node must have ≥ 5% inliers

        std::vector<bool> inQueue(N, false);
        inQueue[seedNode] = true;

        // Enqueue all nodes adjacent to the seed node.
        const NodeDesc& seedNd = cloud->node(seedNode);
        std::vector<int> queue;
        queue.reserve(64);
        for (int j = 0; j < N; ++j) {
            if (inQueue[j]) continue;
            const NodeDesc& cand = cloud->node(j);
            if (aabbGapSq(seedNd.bmin, seedNd.bmax, cand.bmin, cand.bmax)
                    <= adjGapSqThresh) {
                inQueue[j] = true;
                queue.push_back(j);
            }
        }

        while (!queue.empty()) {
            // Swap to process the current frontier, accumulate next frontier.
            std::vector<int> current;
            std::swap(current, queue);

            for (int nodeIdx : current) {
                const NodeDesc& nd = cloud->node(nodeIdx);

                // Fast AABB-plane distance check: skip if the whole box is too far.
                if (!aabbOverlapsPlane(nd.bmin, nd.bmax, normal, d, tolerance))
                    continue;

                // Load point data and count inliers.
                std::vector<Point3f> pts;
                cloud->loadNodeData(nodeIdx, pts);
                if (pts.empty()) continue;

                std::vector<uint32_t> inliers;
                inliers.reserve(pts.size() / 8);
                for (uint32_t i = 0; i < static_cast<uint32_t>(pts.size()); ++i) {
                    float dist = pts[i].x * normal[0]
                               + pts[i].y * normal[1]
                               + pts[i].z * normal[2] - d;
                    if (std::abs(dist) <= tolerance)
                        inliers.push_back(i);
                }

                // Require a minimum inlier ratio: prevents weak connections through
                // boundary nodes that straddle the surface edge.
                const uint32_t minInliers =
                    std::max(uint32_t(3),
                             static_cast<uint32_t>(pts.size() * minInlierRatio));
                if (inliers.size() < minInliers)
                    continue;  // node fails: do NOT expand neighbors (acts as barrier)

                // Node passes: add to selection and expand its neighborhood.
                result.totalSelected  += inliers.size();
                result.byNode[nodeIdx] = std::move(inliers);

                for (int j = 0; j < N; ++j) {
                    if (inQueue[j]) continue;
                    const NodeDesc& cand = cloud->node(j);
                    if (aabbGapSq(nd.bmin, nd.bmax, cand.bmin, cand.bmax)
                            <= adjGapSqThresh) {
                        inQueue[j] = true;
                        queue.push_back(j);
                    }
                }
            }
        }

        return result;
    }));
}

// ── findLeaf ──────────────────────────────────────────────────────────────────

int PlaneSelector::findLeaf(float x, float y, float z) const
{
    if (cloud_->nodeCount() == 0) return 0;

    auto contains = [](const float* bmin, const float* bmax,
                       float x, float y, float z) {
        return x >= bmin[0] && x <= bmax[0]
            && y >= bmin[1] && y <= bmax[1]
            && z >= bmin[2] && z <= bmax[2];
    };

    const NodeDesc& root = cloud_->node(0);
    if (!contains(root.bmin, root.bmax, x, y, z)) return 0;

    int cur = 0;
    while (true) {
        const NodeDesc& nd = cloud_->node(cur);
        bool descended = false;
        for (int c = 0; c < 8; ++c) {
            if (nd.childIdx[c] < 0) continue;
            const NodeDesc& ch = cloud_->node(nd.childIdx[c]);
            if (contains(ch.bmin, ch.bmax, x, y, z)) {
                cur = nd.childIdx[c];
                descended = true;
                break;
            }
        }
        if (!descended) return cur;
    }
}

// ── aabbGapSq ────────────────────────────────────────────────────────────────
//   Squared Euclidean gap between two AABBs.
//   Returns 0 if the AABBs touch or overlap on every axis.

float PlaneSelector::aabbGapSq(const float* amin, const float* amax,
                               const float* bmin, const float* bmax)
{
    float dx = std::max(0.f, std::max(amin[0] - bmax[0], bmin[0] - amax[0]));
    float dy = std::max(0.f, std::max(amin[1] - bmax[1], bmin[1] - amax[1]));
    float dz = std::max(0.f, std::max(amin[2] - bmax[2], bmin[2] - amax[2]));
    return dx*dx + dy*dy + dz*dz;
}

// ── aabbOverlapsPlane ─────────────────────────────────────────────────────────

bool PlaneSelector::aabbOverlapsPlane(const float* bmin, const float* bmax,
                                      const float normal[3], float d, float tol)
{
    float cx = (bmin[0] + bmax[0]) * 0.5f;
    float cy = (bmin[1] + bmax[1]) * 0.5f;
    float cz = (bmin[2] + bmax[2]) * 0.5f;
    float hx = (bmax[0] - bmin[0]) * 0.5f;
    float hy = (bmax[1] - bmin[1]) * 0.5f;
    float hz = (bmax[2] - bmin[2]) * 0.5f;
    float centerDist = cx*normal[0] + cy*normal[1] + cz*normal[2] - d;
    float reach      = hx*std::abs(normal[0]) + hy*std::abs(normal[1]) + hz*std::abs(normal[2]);
    return (std::abs(centerDist) - reach) <= tol;
}

// ── jacobi3 ───────────────────────────────────────────────────────────────────
//   Classic Jacobi diagonalisation for a 3×3 symmetric matrix.
//   evec[row][col]: the i-th eigenvector is column i = {evec[0][i], evec[1][i], evec[2][i]}.

void PlaneSelector::jacobi3(float A[3][3], float eval[3], float evec[3][3])
{
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            evec[i][j] = (i == j) ? 1.f : 0.f;

    for (int iter = 0; iter < 50; ++iter) {
        int p = 0, q = 1;
        float maxOff = std::abs(A[0][1]);
        if (std::abs(A[0][2]) > maxOff) { p = 0; q = 2; maxOff = std::abs(A[0][2]); }
        if (std::abs(A[1][2]) > maxOff) { p = 1; q = 2; }
        if (maxOff < 1e-10f) break;

        float theta = 0.5f * (A[q][q] - A[p][p]) / A[p][q];
        float t = (theta >= 0.f)
                ? 1.f / (theta + std::sqrt(1.f + theta*theta))
                : 1.f / (theta - std::sqrt(1.f + theta*theta));
        float c = 1.f / std::sqrt(1.f + t*t);
        float s = t * c;

        float App = A[p][p], Aqq = A[q][q], Apq = A[p][q];
        A[p][p] = c*c*App - 2.f*c*s*Apq + s*s*Aqq;
        A[q][q] = s*s*App + 2.f*c*s*Apq + c*c*Aqq;
        A[p][q] = A[q][p] = 0.f;

        int r = 3 - p - q;
        float Apr = A[p][r], Aqr = A[q][r];
        A[p][r] = A[r][p] =  c*Apr - s*Aqr;
        A[q][r] = A[r][q] =  s*Apr + c*Aqr;

        for (int i = 0; i < 3; ++i) {
            float vp = evec[i][p], vq = evec[i][q];
            evec[i][p] =  c*vp - s*vq;
            evec[i][q] =  s*vp + c*vq;
        }
    }

    for (int i = 0; i < 3; ++i) eval[i] = A[i][i];
    for (int i = 0; i < 2; ++i)
        for (int j = i+1; j < 3; ++j)
            if (eval[j] < eval[i]) {
                std::swap(eval[i], eval[j]);
                for (int k = 0; k < 3; ++k) std::swap(evec[k][i], evec[k][j]);
            }
}

// ── fitPlanePCA ───────────────────────────────────────────────────────────────

bool PlaneSelector::fitPlanePCA(const Point3f* pts, uint32_t count,
                                float normal[3], float& d)
{
    if (count < 3) return false;

    double cx = 0, cy = 0, cz = 0;
    for (uint32_t i = 0; i < count; ++i) { cx += pts[i].x; cy += pts[i].y; cz += pts[i].z; }
    cx /= count; cy /= count; cz /= count;

    double c00=0, c01=0, c02=0, c11=0, c12=0, c22=0;
    for (uint32_t i = 0; i < count; ++i) {
        double dx = pts[i].x-cx, dy = pts[i].y-cy, dz = pts[i].z-cz;
        c00+=dx*dx; c01+=dx*dy; c02+=dx*dz;
        c11+=dy*dy; c12+=dy*dz; c22+=dz*dz;
    }

    float A[3][3] = {
        {float(c00),float(c01),float(c02)},
        {float(c01),float(c11),float(c12)},
        {float(c02),float(c12),float(c22)}
    };
    float eval[3], evec[3][3];
    jacobi3(A, eval, evec);

    normal[0] = evec[0][0]; normal[1] = evec[1][0]; normal[2] = evec[2][0];
    float len = std::sqrt(normal[0]*normal[0]+normal[1]*normal[1]+normal[2]*normal[2]);
    if (len < 1e-8f) return false;
    normal[0]/=len; normal[1]/=len; normal[2]/=len;
    d = float(cx)*normal[0] + float(cy)*normal[1] + float(cz)*normal[2];
    return true;
}

// ── fitPlaneRobust ────────────────────────────────────────────────────────────
//   RANSAC (100 iters, 3-point samples) followed by a PCA refinement on the
//   inlier set.  Deterministic: fixed seed so results are reproducible.

bool PlaneSelector::fitPlaneRobust(const Point3f* pts, uint32_t count, float tol,
                                   float normal[3], float& d)
{
    if (count < 3) return false;

    std::mt19937 rng(0xC0FFEE42u);
    std::uniform_int_distribution<uint32_t> pick(0, count - 1);

    int   bestCount = 0;
    float bestN[3] = {}, bestD = 0.f;

    const int iters = std::min(200, std::max(50, static_cast<int>(count / 100)));

    for (int it = 0; it < iters; ++it) {
        // Sample 3 distinct points.
        uint32_t ia = pick(rng), ib = pick(rng), ic = pick(rng);
        if (ia == ib || ia == ic || ib == ic) { --it; continue; }

        // Plane normal via cross product.
        float ax = pts[ib].x-pts[ia].x, ay = pts[ib].y-pts[ia].y, az = pts[ib].z-pts[ia].z;
        float bx = pts[ic].x-pts[ia].x, by = pts[ic].y-pts[ia].y, bz = pts[ic].z-pts[ia].z;
        float nx = ay*bz - az*by, ny = az*bx - ax*bz, nz = ax*by - ay*bx;
        float len = std::sqrt(nx*nx + ny*ny + nz*nz);
        if (len < 1e-8f) { --it; continue; }
        nx/=len; ny/=len; nz/=len;
        float pd = pts[ia].x*nx + pts[ia].y*ny + pts[ia].z*nz;

        // Count inliers.
        int cnt = 0;
        for (uint32_t k = 0; k < count; ++k)
            if (std::abs(pts[k].x*nx + pts[k].y*ny + pts[k].z*nz - pd) <= tol)
                ++cnt;

        if (cnt > bestCount) {
            bestCount = cnt; bestN[0]=nx; bestN[1]=ny; bestN[2]=nz; bestD=pd;
        }
    }

    if (bestCount < 3) return false;

    // PCA-refine on the RANSAC inlier set for sub-voxel accuracy.
    std::vector<Point3f> inliers;
    inliers.reserve(static_cast<size_t>(bestCount));
    for (uint32_t k = 0; k < count; ++k)
        if (std::abs(pts[k].x*bestN[0]+pts[k].y*bestN[1]+pts[k].z*bestN[2]-bestD) <= tol)
            inliers.push_back(pts[k]);

    float refN[3], refD;
    if (fitPlanePCA(inliers.data(), static_cast<uint32_t>(inliers.size()), refN, refD)) {
        // Keep orientation consistent with RANSAC normal.
        if (refN[0]*bestN[0]+refN[1]*bestN[1]+refN[2]*bestN[2] < 0.f) {
            refN[0]=-refN[0]; refN[1]=-refN[1]; refN[2]=-refN[2]; refD=-refD;
        }
        normal[0]=refN[0]; normal[1]=refN[1]; normal[2]=refN[2]; d=refD;
    } else {
        normal[0]=bestN[0]; normal[1]=bestN[1]; normal[2]=bestN[2]; d=bestD;
    }
    return true;
}
