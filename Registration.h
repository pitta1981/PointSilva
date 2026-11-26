#pragma once
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <utility>
#include <vector>

class ICloudSource;

// ─────────────────────────────────────────────────────────────────────────────
//  Registration — rigid alignment of one point cloud onto another
// ─────────────────────────────────────────────────────────────────────────────
//
//   Two steps, as a surveyor would do it:
//
//   • coarse  fitRigid(): the user picks homologous points in the two clouds
//             and the rigid motion minimising the sum of squared distances
//             between the pairs is found in closed form (Horn 1987, unit
//             quaternions). Three non-collinear pairs determine it; more
//             pairs average out picking error, and each pair's residual tells
//             a wrong pick apart.
//
//   • fine    gicp(): Generalized-ICP (Segal, Haehnel, Thrun 2009). Every
//             point carries the covariance of its neighbourhood, flattened to
//             a disc (the local surface: small along the normal, unit in the
//             plane); a correspondence costs the Mahalanobis distance under
//             the sum of the two discs. That is plane-to-plane ICP: points
//             may slide along a common surface but not off it, so it
//             converges from further away and to a better optimum than
//             point-to-point ICP on scans that sample a surface differently.
//             The cost is minimised by Gauss-Newton on SE(3) (rotation by its
//             axis-angle increment), correspondences re-found each iteration
//             within a distance that shrinks coarse-to-fine.
//
//   All maths in double; the caller works in a frame close to the data (the
//   reference cloud's local frame, centred on its sample), never in raw
//   geodetic coordinates where float storage would cost precision.

struct Vec3d { double x = 0, y = 0, z = 0; };

// Rigid motion  y = R·x + t.
struct Rigid3d {
    double R[3][3] = { {1, 0, 0}, {0, 1, 0}, {0, 0, 1} };
    double t[3]    = { 0, 0, 0 };

    Vec3d   apply(const Vec3d& p) const;
    Rigid3d inverse() const;
    Rigid3d operator*(const Rigid3d& o) const;   // this ∘ o (o first)
    static Rigid3d translation(double x, double y, double z);
    // Row-major 4×4 (the layout of vtkMatrix4x4 and of the Rust importer).
    std::array<double, 16> toMatrix() const;
    static bool fromMatrix(const double m[16], Rigid3d& out);   // false if not rigid
    // Rotation angle in degrees and translation length, for reporting.
    double angleDeg() const;
    double translationNorm() const;
};

// The row-major 4×4 as text — four lines of four numbers at full precision —
// and back from 16 numbers with any separators (false if not rigid). The
// format of the matrix files the alignment window and the command line read
// and write (--transform-file, --init-file).
std::string rigidToText(const Rigid3d& T);
bool rigidFromText(const std::string& text, Rigid3d& out);

// ── Coarse: homologous point pairs ───────────────────────────────────────────
//   Finds T minimising Σ w_i |T·src_i − dst_i|². Returns false with fewer than
//   three pairs or when they are (nearly) collinear — the rotation about
//   their line is then undetermined. `residuals` (optional) gets |T·src_i −
//   dst_i| per pair, `rms` the root mean square of those.
bool fitRigid(const std::vector<Vec3d>& src, const std::vector<Vec3d>& dst,
              Rigid3d& out, std::vector<double>* residuals = nullptr,
              double* rms = nullptr, const std::vector<double>* weights = nullptr);

// ── Static kd-tree over 3-D points (indices into the caller's array) ─────────
class KdTree3 {
public:
    explicit KdTree3(const std::vector<Vec3d>& pts);
    // Nearest point within sqrt(maxD2); -1 if none. d2 receives the squared distance.
    int nearest(const Vec3d& q, double maxD2, double* d2 = nullptr) const;
    // The k nearest points (fewer if the cloud is smaller), closest first.
    void knn(const Vec3d& q, int k, std::vector<int>& idx, std::vector<double>& d2) const;

private:
    struct Node { double split; int axis; int first, count; int left, right; };
    int  build(int first, int count);
    void nn(int ni, const Vec3d& q, double& best, int& bi) const;
    void knnRec(int ni, const Vec3d& q, int k, std::vector<std::pair<double, int>>& heap) const;
    const std::vector<Vec3d>& pts_;
    std::vector<int>  order_;
    std::vector<Node> nodes_;
};

// ── Fine: Generalized-ICP ────────────────────────────────────────────────────
struct GicpParams {
    double maxCorrDist  = 1.0;    // correspondence distance of the first stage (frame units)
    double minCorrDist  = 0.0;    // the coarse-to-fine schedule stops here (0: 1/8 of the first)
    int    maxIterations = 30;    // per stage
    int    kNeighbours  = 20;     // neighbourhood of a point's covariance
    double planeEpsilon = 1e-3;   // disc thickness relative to its radius (Segal: 1e-3)
    double epsRotation  = 1e-6;   // convergence: increment below this (rad)…
    double epsTranslation = 1e-5; // …and this (frame units)
};

struct GicpResult {
    Rigid3d T;                    // source → target
    bool    ok         = false;
    bool    converged  = false;   // the last stage converged (vs. iteration cap)
    int     iterations = 0;       // total over the stages
    double  rms        = 0;       // RMS Euclidean distance of the final correspondences
    double  fitness    = 0;       // fraction of source points with a correspondence
    double  finalCorrDist = 0;    // distance threshold of the last stage
    size_t  correspondences = 0;
    std::string error;            // why ok is false
};

// Progress: (stage, iteration, rms, fitness). Return false to cancel.
using GicpProgress = std::function<bool(int, int, double, double)>;

// Aligns `source` onto `target`, starting from `init` (source → target).
GicpResult gicp(const std::vector<Vec3d>& target, const std::vector<Vec3d>& source,
                const Rigid3d& init, const GicpParams& params,
                const GicpProgress& progress = {});

// ── Samples of an octree cloud for the fine alignment ────────────────────────
//   Up to `budget` points of `cloud` lying in the box [lo, hi] (cloud-local
//   frame), as evenly as the octree allows: whole levels from the root while
//   they fit, then an even share of the next one. Internal nodes are uniform
//   samples of their subtrees, so this is a density-capped sample of the box
//   — dense areas give no more than their share. Returned in the cloud's
//   local frame, in double. `cancel` (optional) is polled between nodes.
std::vector<Vec3d> sampleCloudBox(const ICloudSource& cloud, const double lo[3], const double hi[3],
                                  size_t budget, const std::atomic<bool>* cancel = nullptr);

// Median distance between neighbouring points of a sample (the scale for the
// default correspondence distances). Looks at up to 2000 points.
double medianSpacing(const std::vector<Vec3d>& pts, const KdTree3& tree);

// ── Fine alignment of two octree clouds ──────────────────────────────────────
//   The whole fine step on two clouds in their own local frames (world =
//   local + origin): samples of their overlap under `initWorld`, G-ICP in a
//   frame centred on the reference sample, and the result back in world
//   coordinates. initWorld / result map MOVING world → REFERENCE world.
struct FineAlignParams {
    size_t refSamples = 600000;
    size_t movSamples = 300000;
    double maxCorrDist = 0;       // 0: automatic (from the coarse residual and the point spacing)
    double coarseRms   = 0;       // residual of the coarse alignment, if known
    int    maxIterations = 30;
};

struct FineAlignResult {
    bool        ok = false;
    std::string error;
    Rigid3d     worldT;           // moving world → reference world
    GicpResult  gicp;
    size_t      refPoints = 0, movPoints = 0;
    double      spacing = 0;      // median spacing of the reference sample
};

FineAlignResult fineAlign(const ICloudSource& ref, const double refOrigin[3],
                          const ICloudSource& mov, const double movOrigin[3],
                          const Rigid3d& initWorld, const FineAlignParams& params,
                          const GicpProgress& progress = {},
                          const std::atomic<bool>* cancel = nullptr);

// The box (in `to`'s frame) of the box [lo, hi] mapped by T.
void transformBox(const Rigid3d& T, const double lo[3], const double hi[3], double outLo[3], double outHi[3]);
