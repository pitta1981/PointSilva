#pragma once
#include "ICloudSource.h"
#include <QString>
#include <mutex>
#include <unordered_map>
#include <vector>
#include <array>
#include <cstdint>

// Two-level density:
//   • Per-node (fast, metadata-only): subtree point count / AABB volume.
//     Used for internal nodes.  Computed by compute() in O(N_nodes).
//   • Per-point (accurate, needs data): sphere neighbour count / sphere volume.
//     Used for leaf nodes.  Computed by computeLeafPoints() in O(n) per leaf
//     using a voxel hash-grid.  Called from background threads — thread-safe.
class DensityMap {
public:
    // Phase 1 — metadata only, O(N_nodes), no disk I/O.
    void compute(const ICloudSource& cloud);

    // Phase 2 — per-point density for one leaf node.
    // Thread-safe; results stored in pointDens_[nodeIdx].
    void computeLeafPoints(int nodeIdx,
                           const Point3f* pts, uint32_t count,
                           const float bmin[3], const float bmax[3]);

    bool save(const QString& path) const;
    bool load(const QString& path);

    bool  isReady()             const { return !nodeDensity_.empty(); }
    // Nodes this map was computed (or loaded) for: must equal the cloud's node
    // count before densityForNode() may be indexed by its nodes.
    size_t nodeCount()          const { return nodeDensity_.size(); }
    float densityForNode(int i) const { return nodeDensity_[static_cast<size_t>(i)]; }
    float minDensity()          const { return minVal_; }
    float maxDensity()          const { return maxVal_; }

    // Per-point densities for a leaf node, or nullptr if not yet computed.
    const std::vector<float>* pointDensities(int nodeIdx) const;

    // Log-scale blue→cyan→green→yellow→red colormap.
    std::array<uint8_t, 3> colorize(float density) const;

private:
    std::vector<float>                          nodeDensity_;
    mutable std::mutex                          pointDensMutex_;
    std::unordered_map<int, std::vector<float>> pointDens_;
    float minVal_ = 0.f;
    float maxVal_ = 1.f;

    // log(minVal_) / log(maxVal_), cached — see updateLogRange().
    void  updateLogRange();
    bool  logValid_ = false;
    float logMin_   = 0.f;
    float logMax_   = 0.f;
};
