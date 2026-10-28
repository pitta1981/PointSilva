#pragma once
#include "ICloudSource.h"
#include "LassoSelector.h"   // SelectionResult
#include <QObject>
#include <QString>
#include <vector>
#include <memory>
#include <cstdint>
#include <array>
#include <string>

struct OrtState;  // pimpl — ORT types only in .cpp

// ── Model version ────────────────────────────────────────────────────────────
//   Detected from the loaded ONNX graph's own input names, not the file path
//   (openCloudSource-style content sniffing): V1's first input is "pts"
//   (xyz+reflectance, batch dim of 1, fixed N1=128/N2=32/N3=8 levels padded
//   to size). V2's first input is "feats" (intensity+height-above-ground,
//   no batch dim, every level dynamic — see runOneTileV2() in the .cpp for
//   why this needs an entirely different tensor-building path, not just
//   different input names).
enum class ModelKind { V1, V2 };

// V2's hyperparameters. Loaded from a JSON sidecar next to the .onnx file
// (<model>.json or <model>_onnx_contract.json — see export_onnx.py in the
// training repo, which writes exactly this schema) so a v3 model with the
// same schema needs no C++ change. Falls back to these defaults, matching
// the first shipped v2 model, when no sidecar is found.
struct V2Contract {
    float levelVoxel[4]      = { 0.08f, 0.20f, 0.40f, 0.80f };  // grid size per level (m)
    float levelRadius[4]     = { 0.20f, 0.50f, 1.00f, 2.00f };  // self/down search radius per level (m)
    int   kSelf[4]           = { 20, 25, 25, 25 };
    int   kDown              = 25;
    // Calibrated for classify_large.py's 50 m production tiles — too big to
    // add whole around an interactive tileRadius of a few metres (a naive
    // sum makes the gather sphere's VOLUME balloon by tens of ×). See
    // startClassification's V2 branch: the buffer actually used is
    // V2_CONTEXT_M (1 m, see the .cpp).
    float recommendedBufferM = 8.0f;
    // Soft cap on level-0 points per tile (region_points in the contract —
    // the density the model was tuned/validated around). Unlike V1, V2 has
    // no fixed pooling sizes to bound cost automatically, so a dense cloud
    // + a generous tileRadius can otherwise feed the model tens of
    // thousands of points per tile with no ceiling at all.
    int   regionPointsCap    = 16384;
};

// ── KPConvClassifier ──────────────────────────────────────────────────────────
//   Out-of-core semantic segmentation using a pre-trained KPConv ONNX model.
//
//   Architecture: KPConv-SegNet trained on Paris-Lille-3D (NPM3D, 10 classes).
//     Input:  up to N0 points sampled from a sphere around a clicked location.
//             Features: (x, y, z, reflectance) — Point3f carries no lidar
//             intensity, so reflectance is the point's red channel, rescaled
//             between the 1st/99th percentile of the WHOLE cloud (CloudStats).
//     Output: one SelectionResult per class (empty if class has no points).
//
//   Fixed ONNX shapes that must be respected:
//     N1=128, N2=32, N3=8   (hierarchical levels after voxel downsampling)
//     K=25                   (max neighbours per query in radius search)
//     N0 is dynamic (batch + N0 axes are declared dynamic in the graph).
//
//   Input sampling — voxel grid with barycentres:
//     All points within (radius + R_TILE) of the click are binned into a
//     world-anchored voxel grid of user-chosen `spacing`.  Each voxel becomes
//     ONE model input point at the barycentre of its points (mean position,
//     mean reflectance).  Every raw point contributes, so the input no longer
//     depends on which point happens to be read first, and its density is the
//     same for every scanner: `spacing` is the knob that makes clouds of
//     different density / noise look alike to the model.
//
//   Inference strategy — tiled spheres with voting:
//     The query region is covered by overlapping spheres of radius
//     `tileRadius` (default 3 m, calibrated against the model's BatchNorm
//     statistics — see TILE_STRIDE_RATIO in the .cpp).  Each tile feeds the
//     voxels inside it to the model; every voxel accumulates the softmax
//     probabilities of all tiles that saw it, weighted by closeness to the
//     tile centre (border predictions have less context).  The final class
//     of a voxel is the argmax of the accumulated votes.  Tiles are only
//     placed where there are points; V2 uses a wider stride (= tileRadius)
//     with centres at each cell's centroid — see V2_TILE_STRIDE_RATIO.
//     classificationProgress() is emitted after every tile.
//
//   Output: every raw point within `radius` inherits the class of its voxel,
//   so hiding / labelling a class acts on the full-resolution cloud.
//
//   Usage:
//     classifier.startClassification(x, y, z, radius, spacing);
//     // → emits classificationProgress() repeatedly while running
//     // → emits classificationComplete(perClass) on the GUI thread when done

class KPConvClassifier : public QObject
{
    Q_OBJECT
public:
    static constexpr int NUM_CLASSES = 13;   // max supported: NPM3D 0..9 + stairs/roofs/windows (v4)

    // Human-readable class name (label 0 = "unclassified")
    static const char* className(int c);
    // Stable display colour per class
    static void classColor(int c, uint8_t& r, uint8_t& g, uint8_t& b);

    explicit KPConvClassifier(ICloudSource* cloud, QObject* parent = nullptr);
    ~KPConvClassifier() override;

    // Call before startClassification().  Resets any existing ORT session
    // and loads the new one synchronously (cheap — session creation is
    // milliseconds) so modelKind() and modelLoaded() are available right
    // away, before any classification runs.  A load failure is silent here;
    // startClassification() reports it through classificationFailed().
    void setModelPath(const QString& path);

    // Valid only after a successful load (see modelLoaded()). V1 until then.
    ModelKind modelKind() const { return modelKind_; }

    // Path of the loaded cloud file: its <path>.ooc1stats sidecar caches the
    // cloud-wide reflectance bounds (see CloudStats).  Without it the bounds
    // are still computed, just not persisted.
    void setStatsPath(const QString& cloudPath);

    // Async: voxelise the region (cx,cy,cz)±radius at `spacing` metres, run
    // KPConv inference on overlapping tiles of radius `tileRadius`, and emit
    // classificationComplete() or classificationFailed() on the main thread
    // when done.  classificationProgress() is emitted after every tile.
    void startClassification(float cx, float cy, float cz,
                             float radius = 10.0f, float spacing = 0.10f,
                             float tileRadius = 3.0f);

    bool isRunning() const { return running_; }

signals:
    // Emitted after each tile from the background thread (queued delivery).
    // etaSeconds: rolling estimate of remaining time.
    void classificationProgress(int done, int total, double etaSeconds);
    // perClass[c] contains all points predicted as class c.
    void classificationComplete(std::vector<SelectionResult> perClass);
    void classificationFailed(QString error);
    // Emitted from setModelPath() once the new model is loaded and
    // modelKind() reflects it (GUI thread — setModelPath() is synchronous).
    void modelLoaded();

private:
    struct TilePt {
        float x, y, z;
        // V1: reflectance, normalised to [0,1] with cloud-wide RGB-red
        // bounds. V2: LiDAR intensity, normalised to [0,1] with cloud-wide
        // intensity bounds (CloudStats::intensityQuantile), falling back to
        // the same red-channel proxy as V1 when the source carries no real
        // intensity (CopcCloud/Potree*Cloud). Same field, different meaning
        // per modelKind_ — the two paths never mix a tile.
        float reflectance;
    };

    using Xyz = std::array<float, 3>;

    // Run one ONNX inference on `pts` and write per-point softmax
    // probabilities into `probs` (pts.size() × NUM_CLASSES).  Returns false on
    // ORT error (fills *err).  Tiles too sparse for the model's hierarchy are
    // skipped silently: returns true with `probs` empty.
    bool runOneTile(const std::vector<TilePt>& pts,
                    std::vector<float>& probs, QString* err);

    // V2 equivalent of runOneTile(): builds the 18 unbatched, dynamically-
    // shaped tensors kpurban.net.build_batch()/KPFCNN.forward() expect
    // (feats/xyz0-3/self0-3/down1-3/up1-3/pool1-3) instead of the fixed
    // N1/N2/N3 padded ones V1 uses. Same skip-if-sparse / error contract as
    // runOneTile().
    bool runOneTileV2(const std::vector<TilePt>& pts,
                      std::vector<float>& probs, QString* err);

    // Returns indices (into `xyz`) of kept points after voxel-grid
    // downsampling; truncated to at most maxOut. "First point encountered
    // per cell" — used both for V1's N1/N2/N3 levels and, unpadded, for V2's
    // xyz1..xyz3 (matches the reference _grid_idx()) and, on raw points, for
    // V2's 0.08 m level-0 grid.
    static std::vector<int> voxelDownsample(const std::vector<Xyz>& xyz,
                                            float voxelSize, int maxOut);

    // For each of the N_q query points, return up to k nearest support
    // points within `radius`.  Missing slots filled with -1.
    // Output is flat: result[q*k .. q*k+k-1]. Brute force — fine at V1's
    // small fixed N1/N2/N3, too slow for V2's level 0 (radiusSearchGrid).
    static std::vector<int64_t> radiusSearchFlat(const std::vector<Xyz>& query,
                                                  const std::vector<Xyz>& support,
                                                  float radius, int k);

    // Same contract as radiusSearchFlat, but O(query+support) via a spatial
    // hash (cell size = radius) instead of O(query×support): needed for V2,
    // whose levels can hold thousands of points per tile.
    static std::vector<int64_t> radiusSearchGrid(const std::vector<Xyz>& query,
                                                  const std::vector<Xyz>& support,
                                                  float radius, int k);

    // For each query point, index of nearest support point (1-NN).
    static std::vector<int64_t> nearestNeighbour(const std::vector<Xyz>& query,
                                                  const std::vector<Xyz>& support);

    // Ground surface height under each point of `xyz` (kpurban.data.
    // ground_height(): cell minima on a `cellM`-metre grid, morphological
    // opening at `windowM` metres, nearest-valid hole fill, 3x3 box
    // smoothing). Pure C++ port — no scipy dependency.
    static std::vector<float> groundHeight(const std::vector<Xyz>& xyz,
                                            float cellM = 1.0f, float windowM = 15.0f);

    // Reads <model>.json or <model>_onnx_contract.json next to `onnxPath`
    // (export_onnx.py's schema); returns V2Contract{} defaults if neither
    // file exists or parsing fails.
    static V2Contract loadV2Contract(const QString& onnxPath);

    bool initOrt(QString* err);

    ICloudSource* cloud_;
    QString   modelPath_;
    QString   statsPath_;
    // Cloud-wide reflectance bounds (0..1), filled by the first classification.
    bool      reflReady_ = false;
    float     reflLo_ = 0.f, reflHi_ = 1.f;
    // Cloud-wide LiDAR intensity bounds (raw units), filled alongside
    // reflLo_/reflHi_ in the same out-of-core pass (see CloudStats). Only
    // meaningful for V2, and only when hasRealIntensity_ — a cloud with no
    // attribute stream (CopcCloud/Potree*Cloud, or a source with no
    // Intensity field) falls back to the same red-channel proxy V1 uses.
    bool      hasRealIntensity_ = false;
    float     intensityLo_ = 0.f, intensityHi_ = 1.f;
    bool      running_ = false;
    std::unique_ptr<OrtState> ort_;

    ModelKind   modelKind_ = ModelKind::V1;
    int         modelClasses_ = 10;   // logits width of the loaded model (<= NUM_CLASSES)
    void softmaxRows(const float* logits, int n, std::vector<float>& probs) const;
    V2Contract  v2Contract_;
    // Owned copies of the loaded graph's actual input/output names, in
    // graph order — Ort::Session::Run() needs const char*, and the
    // AllocatedStringPtr from GetInputNameAllocated() doesn't outlive the
    // call that produced it.
    std::vector<std::string> inNames_;
    std::string               outName_;
};
