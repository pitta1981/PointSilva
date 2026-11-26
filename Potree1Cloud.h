#pragma once
#include "ICloudSource.h"
#include <QString>
#include <vector>
#include <cstdint>

// ─────────────────────────────────────────────────────────────────────────────
//  Potree1Cloud — legacy-format backend: Potree 1.x (cloud.js, one .bin file
//  per octree node, as produced by potree/PotreeConverter 1.7, BINARY output)
// ─────────────────────────────────────────────────────────────────────────────
//
//   The pre-2.0 layout has no combined octree/hierarchy file: every node's
//   points live in their OWN file, and the hierarchy is only an index used to
//   discover which nodes exist without a filesystem walk:
//
//     cloud.js        root bbox, point-attribute layout, scale, and the
//                     hierarchyStepSize that governs the directory/chunk
//                     nesting below.
//     data/.../*.hrc  one per "chunk" (chunk root + hierarchyStepSize levels
//                     below it): a flat array of 5-byte records (childMask,
//                     numPoints) in breadth-first order. A record at exactly
//                     the chunk boundary is a "proxy" continued, if it has
//                     children, by a NESTED .hrc file at that node's own
//                     path.
//                     Its numPoints field is NOT a usable point count: the
//                     writer only counts points admitted to an INNER node's
//                     subsample, so every LEAF reports 0 while its file holds
//                     a full payload. Node sizes therefore come from the
//                     files themselves — see loadImpl.
//     data/.../*.bin  one node's points. The path is DETERMINISTIC from the
//                     node's octree-address string (see hierarchyPathFor
//                     below) — never stored on disk.
//
//   Point positions are int32 RELATIVE TO EACH NODE'S OWN BBOX MIN (not a
//   single global origin like every other backend here), so per-node AABBs
//   — themselves not stored either — must be reconstructed in double
//   precision by recursively halving cloud.js's root bbox along the same
//   child-bit convention Potree 2.0 also uses (bit2=x, bit1=y, bit0=z, the
//   OPPOSITE axis order from this codebase's own childIdx[x|y<<1|z<<2]).
//
//   Colour is only present if the dataset was generated with `-a RGB`; the
//   PotreeConverter 1.7 CLI default is position-only.
class Potree1Cloud : public ICloudSource {
public:
    Potree1Cloud() = default;
    ~Potree1Cloud() override = default;

    // Cheap content sniff: filename is cloud.js, parses as JSON, and
    // pointAttributes is an array (BINARY output; the LAS/LAZ string form
    // is out of scope). Does not touch the octree itself.
    static bool isPotree1File(const QString& path);

    // Parse cloud.js and the full .hrc chain into nodes_. Point data is NOT
    // read — nodes are decoded on demand, like every other backend here.
    bool load(const QString& path, QString* error = nullptr);

    // ── ICloudSource ─────────────────────────────────────────────────────────
    bool loadNodeData(int nodeIdx, std::vector<Point3f>& out) const override;

    const float* globalBmin()  const override { return bmin_; }
    const float* globalBmax()  const override { return bmax_; }
    uint64_t     totalPoints() const override { return totalPoints_; }

    const char*  backendName()   const override { return "Potree1"; }
    uint64_t     storageBytes()  const override;
    QString      formatDetails() const override;

    // ── Potree1 specifics (used by the metrics panel / benchmark report) ─────
    int     maxLevel()        const { return maxLevel_; }
    int     hierarchyStepSize() const { return hierarchyStepSize_; }
    const double* origin()    const override { return origin_; }

private:
    bool loadImpl(const QString& path, QString* error);
    void decodeRecord(const char* rec, int nodeIdx, Point3f& out) const;

    // Directory grouping used both for a node's own file and for the .hrc
    // chunk it belongs to: digits grouped into hierarchyStepSize-sized
    // pieces, joined by '/', trailing PARTIAL group dropped (mirrors
    // PWNode::hierarchyPath()).
    QString hierarchyPathFor(const QString& digits) const;

    QString baseDir_;          // directory containing cloud.js
    QString octreeDir_;        // usually "data"

    std::vector<QString> nodeFile_;    // absolute path to each node's .bin
    std::vector<double>  nodeAabbMin_; // 3 doubles per node, absolute precision

    // ── cloud.js state needed to decode a record ──────────────────────────────
    int      recordStride_ = 0;   // bytes per point (sum of attribute sizes)
    int      posOffset_    = -1;  // byte offset of POSITION_CARTESIAN
    int      rgbOffset_    = -1;  // byte offset of RGBA, -1 = none
    double   scale_        = 1.0; // single scalar, all 3 axes
    double   origin_[3]    = {0, 0, 0};

    float    bmin_[3] = {0, 0, 0};
    float    bmax_[3] = {0, 0, 0};
    float    zmin_    = 0.f;
    float    zrange_  = 1.f;
    uint64_t totalPoints_ = 0;

    int      maxLevel_          = 0;
    int      hierarchyStepSize_ = 5;
};
