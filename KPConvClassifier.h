#pragma once
#include "OocCloud.h"
#include "LassoSelector.h"   // SelectionResult
#include <QObject>
#include <QString>
#include <vector>
#include <memory>
#include <cstdint>
#include <unordered_map>

struct OrtState;  // pimpl — ORT types only in .cpp

// ── KPConvClassifier ──────────────────────────────────────────────────────────
//   Out-of-core semantic segmentation using a pre-trained KPConv ONNX model.
//
//   Architecture: KPConv-SegNet trained on Paris-Lille-3D (NPM3D, 10 classes).
//     Input:  up to N0 points sampled from a sphere around a clicked location.
//             Features: (x, y, z, reflectance) — reflectance is approximated
//             from RGB luminance when actual lidar intensity is unavailable.
//     Output: one SelectionResult per class (empty if class has no points).
//
//   Fixed ONNX shapes that must be respected:
//     N1=128, N2=32, N3=8   (hierarchical levels after voxel downsampling)
//     K=16                   (max neighbours per query in radius search)
//     N0 is dynamic (batch + N0 axes are declared dynamic in the graph).
//
//   Inference strategy — tiled spheres:
//     The query region is partitioned into overlapping spheres of radius R_TILE
//     (= 6 m, matching the training sphere_radius).  Each tile is processed
//     independently, keeping peak RAM proportional to one tile (~tens of MB)
//     rather than the entire cloud.  classificationProgress() is emitted after
//     every tile so the UI can show a progress bar and ETA.
//
//   Usage:
//     classifier.startClassification(x, y, z, radius);
//     // → emits classificationProgress() repeatedly while running
//     // → emits classificationComplete(perClass) on the GUI thread when done

class KPConvClassifier : public QObject
{
    Q_OBJECT
public:
    static constexpr int NUM_CLASSES = 10;   // NPM3D labels 0..9

    // Human-readable class name (label 0 = "unclassified")
    static const char* className(int c);
    // Stable display colour per class
    static void classColor(int c, uint8_t& r, uint8_t& g, uint8_t& b);

    explicit KPConvClassifier(OocCloud* cloud, QObject* parent = nullptr);
    ~KPConvClassifier() override;

    // Call before startClassification().  Resets any existing ORT session
    // so the new model is loaded on the next inference call.
    void setModelPath(const QString& path);

    // Async: tile the region (cx,cy,cz)±radius into overlapping 6-m spheres,
    // run KPConv inference on each tile, and emit classificationComplete() or
    // classificationFailed() on the main thread when done.
    // classificationProgress() is emitted after every tile.
    void startClassification(float cx, float cy, float cz,
                             float radius = 10.0f);

    bool isRunning() const { return running_; }

signals:
    // Emitted after each tile from the background thread (queued delivery).
    // etaSeconds: rolling estimate of remaining time.
    void classificationProgress(int done, int total, double etaSeconds);
    // perClass[c] contains all points predicted as class c.
    void classificationComplete(std::vector<SelectionResult> perClass);
    void classificationFailed(QString error);

private:
    struct CollectedPt {
        float    x, y, z;
        float    reflectance;
        int      nodeIdx;
        uint32_t localIdx;
    };

    using Xyz    = std::array<float, 3>;
    // key = (uint64_t(nodeIdx) << 32) | localIdx  →  predicted class
    using PredMap = std::unordered_map<uint64_t, int8_t>;

    // Collect points from `candidateNodes` within `radius` of (cx,cy,cz).
    // Stops at N0_COLLECT_CAP to bound peak RAM.
    void collectSphere(float cx, float cy, float cz, float radius,
                       const std::vector<int>& candidateNodes,
                       std::vector<CollectedPt>& out) const;

    // Run one ONNX inference on `pts`, write per-point predictions into `pred`.
    // Returns false on ORT error (fills *err).  Sparse tiles (< 16 pts) are
    // skipped silently and return true.
    bool runOneTile(const std::vector<CollectedPt>& pts,
                    PredMap& pred, QString* err);

    // Returns indices (into `xyz`) of kept points after voxel-grid
    // downsampling; truncated to at most maxOut.
    static std::vector<int> voxelDownsample(const std::vector<Xyz>& xyz,
                                            float voxelSize, int maxOut);

    // For each of the N_q query points, return up to k nearest support
    // points within `radius`.  Missing slots filled with -1.
    // Output is flat: result[q*k .. q*k+k-1].
    static std::vector<int64_t> radiusSearchFlat(const std::vector<Xyz>& query,
                                                  const std::vector<Xyz>& support,
                                                  float radius, int k);

    // For each query point, index of nearest support point (1-NN).
    static std::vector<int64_t> nearestNeighbour(const std::vector<Xyz>& query,
                                                  const std::vector<Xyz>& support);

    bool initOrt(QString* err);

    OocCloud* cloud_;
    QString   modelPath_;
    bool      running_ = false;
    std::unique_ptr<OrtState> ort_;
};
