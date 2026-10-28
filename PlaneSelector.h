#pragma once
#include "ICloudSource.h"
#include "LassoSelector.h"   // reuse SelectionResult
#include <QObject>
#include <QPointer>

// Out-of-core connected surface extraction.
//
// Algorithm:
//   1. findLeaf(seed)            O(depth), reads only node metadata.
//   2. RANSAC on seed node       Robust plane fit (N, d); refined via PCA on inliers.
//   3. BFS region growing        Expands to nodes that are BOTH:
//        (a) spatially adjacent  AABB gap ≤ adjacencyGap (default ≈ connectivity radius)
//        (b) planar              ≥ minInlierRatio of node points within `tolerance`
//
//   Crucially, the BFS only propagates through nodes that PASS the inlier test.
//   Nodes that fail (walls, trees, distant parallel surfaces) act as barriers.
//   This avoids the "infinite slab" problem of a raw plane query.
//
// Parameters:
//   tolerance     max distance from fitted plane (plane thickness), e.g. 0.02 m
//   adjacencyGap  max AABB gap between consecutive nodes in the path, e.g. 0.30 m
//                 — set larger to bridge LiDAR occlusion shadows
//
// Result reuses SelectionResult (same type as LassoSelector).
class PlaneSelector : public QObject
{
    Q_OBJECT
public:
    explicit PlaneSelector(ICloudSource* cloud, QObject* parent = nullptr);

    // Async connected-surface query.
    // (x,y,z): world-space seed point (e.g. from vtkPointPicker).
    void startSelection(float x, float y, float z,
                        float tolerance, float adjacencyGap);

    bool isRunning() const { return running_; }

signals:
    void selectionComplete(SelectionResult result);

private:
    // O(depth) walk: returns the deepest node whose AABB contains (x,y,z).
    int findLeaf(float x, float y, float z) const;

    // RANSAC plane fit, then PCA-refine on inliers.
    // Fills normal[3] (unit) and d (N·centroid).  Returns false if too few pts.
    static bool fitPlaneRobust(const Point3f* pts, uint32_t count, float tol,
                               float normal[3], float& d);

    // PCA plane fit (used to refine RANSAC inliers and as fallback).
    static bool fitPlanePCA(const Point3f* pts, uint32_t count,
                            float normal[3], float& d);

    // 3×3 Jacobi symmetric eigensolver (used by fitPlanePCA).
    static void jacobi3(float A[3][3], float eval[3], float evec[3][3]);

    // True if any point in the AABB might be within tol of the plane N·x = d.
    static bool aabbOverlapsPlane(const float* bmin, const float* bmax,
                                  const float normal[3], float d, float tol);

    // Squared AABB-to-AABB gap distance (0 if touching/overlapping).
    static float aabbGapSq(const float* amin, const float* amax,
                            const float* bmin, const float* bmax);

    ICloudSource* cloud_;
    bool      running_ = false;
};
