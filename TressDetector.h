#pragma once
#include "ICloudSource.h"
#include "LassoSelector.h"   // SelectionResult
#include <QObject>
#include <QPointer>
#include <QString>

// ── TressStats ────────────────────────────────────────────────────────────────
//   Why the run produced what it produced. Emitted next to every result so the
//   thresholds can be tuned against real data instead of guessed at: when a
//   braid is not being found, the criterion that threw it away is the one with
//   the suspicious count. TressDetector::Params has a knob for each of them.
struct TressStats {
    int gathered    = 0;   // points inside the query sphere
    int afterGround = 0;   // survivors of the ground-clearance filter
    int clusters    = 0;   // clusters examined (all refinement levels)
    int accepted    = 0;   // clusters confirmed as braids

    // Rejection tally, one bucket per criterion (see Params below).
    int rejTooSmall    = 0;   // fewer than minClusterPts       → lower it
    int rejTooBig      = 0;   // more than maxClusterPts        → raise it
    int rejHeight      = 0;   // outside [minHeight, maxHeight] → widen it
    int rejAspect      = 0;   // below minVerticalAspect        → lower it
    int rejLinearity   = 0;   // below linearityMin             → lower it
    int rejVerticality = 0;   // below verticalityMin           → lower it
    int rejTube        = 0;   // above maxTubeRadius            → raise it
    int rejDegenerate  = 0;   // PCA failed (collinear/duplicate points)

    // One-line human-readable summary, rejections ordered by count.
    QString summary() const;
};

// ── TressDetector ─────────────────────────────────────────────────────────────
//   Point-and-click detector for "tresse" / braids: the near-vertical streaks
//   of stray points left by a person — or by the operator carrying the
//   instrument — moving through a mobile-scanner acquisition. The scanner head
//   keeps spinning while the subject moves, so each rotation catches them at a
//   slightly different place, leaving thin upright filaments of noise hanging
//   in space, usually detached from the real geometry.
//
//   The user clicks near a suspected braid; everything within `radius` of that
//   point is analysed. This is the same interaction model as the KPConv
//   classifier (which also defaults to a 10 m query sphere).
//
//   Why cluster POINTS and not octree nodes: a node's AABB is the geometric
//   subdivision of its parent cell (see OocCloud::buildNode), never a tight box
//   around the points it holds — so node boxes carry no information about the
//   shape of what is inside them, and a leaf mixes ground, walls and noise in
//   one 50k-point block. Braid geometry only becomes visible once the points
//   themselves are grouped, which is what pass 3 below does.
//
//   Pipeline, run entirely off the UI thread:
//
//   Pass 1 — node prefilter, metadata only, ZERO point-data I/O:
//     Keeps nodes whose AABB intersects the query sphere. The NodeDesc array is
//     tiny and always in RAM, so this walk is essentially free.
//
//   Pass 2 — parallel gather (OpenMP, one task per candidate node):
//     Reads each candidate node's block (zero-copy via mmap when available) and
//     keeps the points inside the sphere, tagged with (nodeIdx, localIdx) so a
//     SelectionResult can be rebuilt at the end. Internal nodes hold a coarse
//     subsample and leaves the rest, and every point belongs to exactly ONE
//     node, so visiting every intersecting node sees every point exactly once.
//
//   Pass 3 — local ground removal (sequential, O(n)):
//     The sphere is divided into columns of side `groundCellSize`, the lowest
//     point in each column is taken as the local ground height, and everything
//     below groundClearance above it is dropped. This matters — a person
//     walking has their feet ON the ground, so without this step their points
//     connect straight into the ground and drown in one huge component.
//     Per-column estimation follows sloped and uneven terrain. A braid over a
//     spot with no ground beneath it merely loses its own bottom slice and is
//     still detected.
//
//   Pass 4 — cluster, classify, refine (clustering sequential, classification
//   parallel over clusters):
//     Survivors are binned into cells of side `clusterTol` and occupied cells
//     are joined into connected components across their 26-neighbourhood, so a
//     cluster's extent really does follow the shape of the object. Each cluster
//     is then classified (see Verdict). Clusters rejected for any reason other
//     than being too small are re-clustered at a finer tolerance and re-tested,
//     up to `refineDepth` times: that recovers braids that merged with a
//     neighbouring braid or brushed against real geometry, which a single
//     tolerance would lose in one oversized blob.
//
//   Only the points of confirmed clusters are flagged — not whole nodes — so
//   the result is precise. Output is a SelectionResult (same type as
//   LassoSelector / PlaneSelector / NoiseFilter), so MainWindow can highlight
//   it and let the user commit it to the PointMask via Hide or Label.
class TressDetector : public QObject
{
    Q_OBJECT
public:
    explicit TressDetector(ICloudSource* cloud, QObject* parent = nullptr);

    // Detection thresholds. Distances are in world units (metres).
    // Defaults are deliberately permissive: a false positive costs one glance,
    // a miss costs a braid left in the cloud. Tighten them with the help of
    // TressStats if too much real geometry is coming back.
    struct Params {
        float radius            = 10.0f;  // query sphere around the clicked point
        float groundClearance   = 0.25f;  // drop points this close to local ground (0 = off)
        float groundCellSize    = 0.50f;  // column size used to estimate ground height
        float clusterTol        = 0.20f;  // cluster connectivity distance / voxel side
        float minHeight         = 0.25f;  // min cluster bbox height
        float maxHeight         = 3.00f;  // max cluster bbox height
        float minVerticalAspect = 1.4f;   // min height / max horizontal extent
        float linearityMin      = 0.30f;  // min (λ2−λ1)/λ2
        float verticalityMin    = 0.70f;  // min |principalAxis · Z| (≈ within 45°)
        float maxTubeRadius     = 0.50f;  // max RMS distance from the fitted line
        int   minClusterPts     = 8;      // below this, PCA is meaningless
        int   maxClusterPts     = 60000;  // above this it is real geometry, not a braid

        // Refinement: re-cluster rejected clusters at clusterTol·refineFactor
        // and re-test, to split braids that merged with their neighbours.
        int   refineDepth       = 1;      // extra levels (0 = refinement off)
        float refineFactor      = 0.5f;   // tolerance shrink per level
        int   refineMaxPts      = 100000; // never refine a cluster bigger than this
    };

    // Launch asynchronous detection around the world-space point (x,y,z)
    // (e.g. from vtkPointPicker). Emits detectionComplete() when done.
    // Pass a default-constructed Params for the stock thresholds above.
    void startDetection(float x, float y, float z, const Params& params);

    bool isRunning() const { return running_; }

signals:
    void detectionComplete(SelectionResult result, TressStats stats);

private:
    ICloudSource* cloud_;
    bool      running_ = false;
};
