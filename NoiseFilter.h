#pragma once
#include "ICloudSource.h"
#include "LassoSelector.h"   // SelectionResult
#include <QObject>
#include <QPointer>

// ── NoiseFilter ───────────────────────────────────────────────────────────────
//   Out-of-core noise and person-ghost detector.
//
//   Two-pass algorithm that exploits the OOC1 node metadata structure:
//
//   Pass 1 — metadata only, O(N_nodes), ZERO point-data I/O:
//     Computes point density = pointCount / AABB_volume for every LEAF node.
//     Builds mean μ and std σ over all leaves.
//     Leaves with density < μ − densitySigma·σ are sparse anomalies
//     (scan artifacts, isolated noise streaks).  All their points are flagged.
//
//   Pass 2 — I/O only on unflagged LEAF nodes:
//     Loads point data and runs PCA via a 3×3 Jacobi eigensolver.
//     Eigenvalue sort (ascending): λ₀ ≤ λ₁ ≤ λ₂.
//     Ratio λ₀/λ₂ classifies local geometry:
//       Plane (road/wall):  λ₀ ≪ λ₂  →  ratio ≈ 0  →  keep
//       Edge (pipe/pole):   λ₀ ≈ λ₁ ≪ λ₂  →  ratio ≈ 0  →  keep
//       Blob (person/car):  λ₀ ≈ λ₁ ≈ λ₂  →  ratio ≈ 1  →  candidate
//     Blob-classified nodes have ALL their points flagged.
//
//   Output is a SelectionResult (same type as LassoSelector / PlaneSelector),
//   so MainWindow can highlight candidates and let the user decide whether to
//   commit them to the PointMask.

class NoiseFilter : public QObject
{
    Q_OBJECT
public:
    explicit NoiseFilter(ICloudSource* cloud, QObject* parent = nullptr);

    // Launch asynchronous detection.  Emits detectionComplete() when done.
    //
    //   densitySigma  — sparse-leaf threshold: flag if density < μ − k·σ  (2.0)
    //   blobRatioMin  — min λ₀/λ₂ to classify a leaf as a blob (0.10)
    void startDetection(float densitySigma = 2.0f,
                        float blobRatioMin = 0.10f);

    bool isRunning() const { return running_; }

signals:
    void detectionComplete(SelectionResult result);

private:
    static float nodeVolume(const float* bmin, const float* bmax);

    // 3×3 Jacobi eigensolver.  Identical to PlaneSelector::jacobi3 but kept
    // private here to avoid coupling the two classes.
    static void jacobi3(float A[3][3], float eval[3], float evec[3][3]);

    // Full PCA of a point set: fills eval[3] (ascending) and centroid[3].
    // Returns false if count < 4 or the cloud is degenerate.
    static bool pca3(const Point3f* pts, uint32_t count,
                     float eval[3], float centroid[3]);

    ICloudSource* cloud_;
    bool      running_ = false;
};
