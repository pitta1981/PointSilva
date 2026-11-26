#pragma once
#include "ICloudSource.h"
#include "FileMapping.h"
#include <QString>
#include <vector>
#include <cstdint>

// ─────────────────────────────────────────────────────────────────────────────
//  Potree2Cloud — standard-format backend: Potree 2.0 (metadata.json /
//  octree.bin / hierarchy.bin, as produced by potree/PotreeConverter 2.x)
// ─────────────────────────────────────────────────────────────────────────────
//
//   Potree 2.0 replaces the legacy one-file-per-node layout with three files:
//
//     metadata.json   attribute layout, global scale/offset, root bbox, and
//                     the hierarchy's chunking parameters (firstChunkSize,
//                     stepSize, depth).
//     hierarchy.bin   a flat array of 22-byte node records (type, childMask,
//                     numPoints, byteOffset, byteSize), written breadth-first
//                     per "chunk" of `stepSize` levels. A record of type
//                     PROXY does not carry real point data — its
//                     byteOffset/byteSize instead locate a NESTED chunk
//                     further down hierarchy.bin, whose own first record
//                     re-describes the same node with real data.
//     octree.bin      every node's points, back to back, as flat
//                     attribute-order records (no compression under the
//                     DEFAULT/UNCOMPRESSED encoding this backend supports).
//
//   Per-node AABBs are not stored on disk; they are reconstructed by
//   recursively halving the root bbox along the same child-bit convention
//   the converter itself uses (bit2=x, bit1=y, bit0=z — the OPPOSITE axis
//   order from this codebase's own childIdx[x | y<<1 | z<<2] convention, so
//   child slots are remapped when NodeDesc is built).
//
//   BROTLI-encoded datasets are out of scope (no brotli dependency here);
//   load() fails with a clear error rather than mis-decoding.
class Potree2Cloud : public ICloudSource {
public:
    Potree2Cloud() = default;
    ~Potree2Cloud() override = default;

    // Cheap content sniff: filename is metadata.json and it parses as a
    // Potree 2.x document (version starts with "2."). Does not touch
    // octree.bin or hierarchy.bin.
    static bool isPotree2File(const QString& path);

    // Parse metadata.json and the full hierarchy.bin into nodes_.
    // Point data is NOT read — nodes are decoded on demand, like COPC/OOC1.
    bool load(const QString& path, QString* error = nullptr);

    // ── ICloudSource ─────────────────────────────────────────────────────────
    bool loadNodeData(int nodeIdx, std::vector<Point3f>& out) const override;
    void prefetchNode(int nodeIdx) const override;

    const float* globalBmin()  const override { return bmin_; }
    const float* globalBmax()  const override { return bmax_; }
    uint64_t     totalPoints() const override { return totalPoints_; }

    const char*  backendName()   const override { return "Potree2"; }
    uint64_t     storageBytes()  const override;
    QString      formatDetails() const override;

    // ── Potree2 specifics (used by the metrics panel / benchmark report) ─────
    double  spacing()  const { return spacing_; }
    bool    hasRgb()   const { return rgbOffset_ >= 0; }
    int     maxLevel() const { return maxLevel_; }
    const double* origin() const override { return origin_; }

private:
    // One octree.bin byte range = one octree node. Parallel to nodes_.
    struct Chunk {
        uint64_t offset     = 0;
        uint64_t byteSize   = 0;
        uint32_t pointCount = 0;
    };

    bool loadImpl(const QString& path, QString* error);
    void decodeRecord(const char* rec, Point3f& out) const;

    std::vector<Chunk> chunks_;
    FileMapping        mapping_;      // octree.bin

    // ── metadata.json state needed to decode a record ─────────────────────────
    int      recordStride_ = 0;   // bytes per point (sum of attribute sizes)
    int      posOffset_    = -1;  // byte offset of "position" within a record
    int      rgbOffset_    = -1;  // byte offset of "rgb" within a record, -1 = none
    double   scale_[3]     = {1, 1, 1};
    double   offset_[3]    = {0, 0, 0};
    double   origin_[3]    = {0, 0, 0};

    float    bmin_[3] = {0, 0, 0};
    float    bmax_[3] = {0, 0, 0};
    float    zmin_    = 0.f;
    float    zrange_  = 1.f;
    uint64_t totalPoints_ = 0;

    double   spacing_  = 0.0;
    int      maxLevel_ = 0;
};
