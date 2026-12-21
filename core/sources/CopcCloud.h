#pragma once
#include "ICloudSource.h"
#include "FileMapping.h"
#include <QString>
#include <vector>
#include <cstdint>

// ─────────────────────────────────────────────────────────────────────────────
//  CopcCloud — standard-format backend: COPC (Cloud Optimized Point Cloud)
// ─────────────────────────────────────────────────────────────────────────────
//
//   COPC (https://copc.io) is a plain LAZ 1.4 file with two additions:
//
//     • a "copc" info VLR describing the root cube of an octree
//       (centre + halfsize) and the point spacing at the root level;
//     • one or more hierarchy EVLR pages listing, for every octree node, its
//       VoxelKey (level, x, y, z), the byte offset and length of the LAZ chunk
//       holding its points, and how many points that is.
//
//   Crucially, a COPC writer stores each node's points as EXACTLY ONE LAZ
//   chunk. That is what makes random access possible: to draw node N you seek
//   to its offset, hand those bytes to an entropy decoder, and get its points
//   back without touching the rest of the file. Structurally this is the same
//   contract OOC1 provides, so the octree translates 1:1 into NodeDesc and
//   every consumer above ICloudSource works unchanged.
//
//   What differs is the cost model, and that is the whole point of having this
//   backend:
//
//     import     none. The file is viewable as it lies on disk, no conversion
//                pass, no second copy of the data. OOC1 needs a full read +
//                octree build + a file roughly the size of the source.
//     payload    every node access must run LASzip entropy decoding and then a
//                scale/offset + colour conversion pass to reach Point3f.
//                OOC1 hands back bytes that are already in that layout.
//     zero-copy  impossible — nodeDataView() is always nullptr, callers fall
//                back to loadNodeData(). OOC1 can point straight into mmap.
//     footprint  ~2-5 bytes/point compressed vs 16 bytes/point for OOC1.
//
//   CloudMetrics records exactly these quantities at runtime, so the trade can
//   be quantified on real data rather than argued about. See CloudBenchmark.h.
//
//   The file is memory-mapped like OOC1, so the compressed bytes are served
//   from the OS page cache in both cases and the measured difference is the
//   decode work rather than an artefact of different I/O paths.
class CopcCloud : public ICloudSource {
public:
    CopcCloud() = default;
    ~CopcCloud() override = default;

    // Cheap content sniff: LAS 1.4 signature + a "copc" info VLR.
    // Does not read point data or the hierarchy.
    static bool isCopcFile(const QString& path);

    // Parse header, COPC info VLR and the full hierarchy into nodes_.
    // Point data is NOT read — nodes are decoded on demand, exactly like OOC1.
    bool load(const QString& path, QString* error = nullptr);

    // ── ICloudSource ─────────────────────────────────────────────────────────
    bool loadNodeData(int nodeIdx, std::vector<Point3f>& out) const override;
    void prefetchNode(int nodeIdx) const override;
    // nodeDataView() stays nullptr and isMapped() stays false: compressed
    // points can never be handed out without a decode into a caller buffer.

    const float* globalBmin()  const override { return bmin_; }
    const float* globalBmax()  const override { return bmax_; }
    uint64_t     totalPoints() const override { return totalPoints_; }

    const char*  backendName()   const override { return "COPC"; }
    uint64_t     storageBytes()  const override;
    QString      formatDetails() const override;

    // ── COPC specifics (used by the metrics panel / benchmark report) ────────
    double  spacing()     const { return spacing_; }
    int     pointFormat() const { return pointFormat_; }
    bool    hasRgb()      const { return rgbOffset_ >= 0; }
    int     maxLevel()    const { return maxLevel_; }
    // Local-coordinate origin subtracted from world coordinates, so float32
    // keeps millimetre precision on UTM-scale data. Same convention as
    // CloudReader's LAS path, so an OOC1 file built from the same source lands
    // in the same local frame.
    const double* origin() const override { return origin_; }
    // Total compressed bytes referenced by the hierarchy (payload only).
    uint64_t compressedPayloadBytes() const { return compressedPayload_; }

private:
    // One LAZ chunk = one octree node. Parallel to nodes_.
    struct Chunk {
        uint64_t offset     = 0;   // absolute file offset of the compressed chunk
        uint32_t byteSize   = 0;   // compressed length
        uint32_t pointCount = 0;
    };

    // load() is a thin exception barrier around this.
    bool loadImpl(const QString& path, QString* error);

    // Reads `len` bytes at `off` into `buf` (used only when mmap is unavailable).
    bool readRaw(uint64_t off, size_t len, std::vector<unsigned char>& buf) const;

    // Converts one raw LAS point record into the runtime layout.
    void decodeRecord(const char* rec, Point3f& out) const;

    std::vector<Chunk> chunks_;
    FileMapping        mapping_;

    // ── LAS/COPC header state needed to decode a record ──────────────────────
    int      pointFormat_ = 0;    // 0-3, 6-8
    int      ebCount_     = 0;    // extra-bytes trailing each record
    size_t   recordLen_   = 0;
    int      rgbOffset_   = -1;   // byte offset of R within a record, -1 = no colour
    double   scale_[3]    = {1, 1, 1};
    double   offset_[3]   = {0, 0, 0};
    double   origin_[3]   = {0, 0, 0};

    float    bmin_[3] = {0, 0, 0};
    float    bmax_[3] = {0, 0, 0};
    float    zmin_    = 0.f;      // for the elevation ramp when there is no RGB
    float    zrange_  = 1.f;
    uint64_t totalPoints_ = 0;

    double   spacing_  = 0.0;
    int      maxLevel_ = 0;
    uint64_t compressedPayload_ = 0;
};
