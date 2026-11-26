#pragma once
#include "ICloudSource.h"
#include <QString>
#include <array>
#include <cstdint>

// ── CloudStats ────────────────────────────────────────────────────────────────
//   Cloud-wide histograms of the R, G, B point channels, estimated out-of-core
//   and persisted next to the cloud in a small sidecar (<cloud>.ooc1stats,
//   ~6 KB), alongside the .ooc1mask / .dens sidecars.
//
//   Why: a consumer that normalises a per-point value must use bounds of the
//   WHOLE cloud, not of the region it happens to look at.  KPConv used to
//   stretch reflectance between the 1st/99th percentile of each 3 m tile, so
//   the same material got a different value in every tile — a patch of pure
//   asphalt was stretched to the full [0,1] range, the same asphalt next to a
//   lawn was not.  On Piazza a red value of 128 reached the model as anything
//   between 0.37 and 1.00, and 16 % of the points changed class (25 % in the
//   most homogeneous tiles) once the bounds were made cloud-wide.
//
//   Sampling: every internal octree node holds a spatially uniform subsample
//   of its subtree, so whole levels 0..L are a uniform sample of the entire
//   cloud.  L is the shallowest level whose cumulative point count reaches
//   kMinSample, which bounds the cost by the sample, not by the cloud size.
//   Measured on Piazza (20 M pts): levels 0–2 (480 k pts) give red p1/p99 =
//   31/229 against 30/226 from a full pass.
struct CloudStats {
    enum Channel { R = 0, G = 1, B = 2 };

    std::array<std::array<uint64_t, 256>, 3> hist{};
    uint64_t sampled  = 0;    // points counted in each histogram
    int      maxLevel = -1;   // deepest octree level included in the sample

    // LiDAR intensity, sampled from the same octree levels as R/G/B — but
    // only when `cloud` is an OocCloud carrying attribute records with an
    // Intensity field (see AttrColoring::attrFieldAvailable). Raw units
    // (LAS uint16, E57 whatever the source used): the range is unknown up
    // front, so the histogram covers [intensityLo, intensityHi] observed in
    // the sample rather than a fixed 0..255 domain like R/G/B.
    // hasIntensity stays false when the source carries no such field —
    // callers must fall back to another proxy (e.g. the red channel).
    bool     hasIntensity     = false;
    double   intensityLo      = 0.0;
    double   intensityHi      = 0.0;
    uint64_t intensitySampled = 0;
    std::array<uint64_t, 256> intensityHist{};

    bool valid() const { return sampled > 0; }

    // Channel value (0..255) below which a fraction q (0..1) of the sample falls.
    int quantile(Channel c, double q) const;

    // Raw intensity value below which a fraction q (0..1) of the sample
    // falls. 0.0 when hasIntensity is false.
    double intensityQuantile(double q) const;

    // One out-of-core pass over octree levels 0..L (see above).
    static CloudStats compute(const ICloudSource& cloud);

    // Reads <cloudPath>.ooc1stats when it still describes this cloud (same file
    // size, modification time and point count); otherwise computes the stats
    // and tries to write the sidecar.  An unwritable directory only means the
    // stats are recomputed next session.  Safe to call from a worker thread.
    static CloudStats loadOrCompute(const ICloudSource& cloud, const QString& cloudPath);

    // After an operation that rewrote the cloud file without changing a single
    // point (compaction): when <cloudPath>.ooc1stats described the file as it
    // was (oldSize, oldMtimeMs), it is re-keyed to the file as it is now, so
    // the stats are not recomputed. Returns false (sidecar left alone) when it
    // is missing or described something else.
    static bool rekeySidecar(const QString& cloudPath, uint64_t oldSize, int64_t oldMtimeMs);
};
