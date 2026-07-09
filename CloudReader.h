#pragma once
#include "OocCloud.h"
#include <QString>
#include <functional>
#include <vector>

// ── BatchCb ────────────────────────────────────────────────────────────────
//   Callback fired by the reader for each batch of decoded points.
//   Arguments: (batch of points moved in, totalPointsInFile).
//   totalPoints may be 0 during the first call if the format does not
//   expose a count upfront.
using BatchCb = std::function<void(std::vector<Point3f>&&, int64_t)>;

// ── BboxInfo ───────────────────────────────────────────────────────────────
//   Result of peekBbox(): bounding-box data extracted from the file header
//   without reading any point data. Used to decide whether streaming is
//   needed and to pre-partition the octree.
struct BboxInfo {
    float   bmin[3] = {}, bmax[3] = {};
    int64_t estimatedPoints = 0;   // 0 if unknown
    bool    valid = false;
};

// ── CloudReader ────────────────────────────────────────────────────────────
//
//   Supported formats
//     .las          native reader, no external library
//     .laz          requires PDAL (cmake -DHAVE_PDAL)
//     .e57          requires libE57Format ≥ 3 (cmake -DHAVE_E57)
//
//   Memory note: read() accumulates nothing; the BatchCb receives points in
//   batches of ~64 k and is responsible for storing them.
//   buildOoc() accumulates everything in RAM → budget = nPoints × 16 bytes.
class CloudReader
{
public:
    // Returns true if the file's extension is supported (compile-time flags apply).
    static bool canRead(const QString& path);

    // Read bounding-box metadata from the file header only (no point data).
    // Fast even for multi-GB files. Returns valid=false if the format or
    // file header does not carry reliable bbox data.
    static BboxInfo peekBbox(const QString& path);

    // Decide whether an import of this size should stream (bounded peak RAM,
    // one read pass + per-sector rebuild) or accumulate all points in memory
    // (simpler, faster, but needs estimatedPoints * 16 bytes of RAM at once).
    // Compares the in-memory footprint against currently available system
    // memory (with a safety margin for OS/other apps and build overhead);
    // falls back to a fixed conservative threshold if that query fails.
    static bool shouldUseStreaming(const BboxInfo& bbox);

    // Currently available (not just total) physical memory, in bytes.
    // Returns -1 if the platform query fails.
    static int64_t availableSystemMemoryBytes();

    // Stream all points from a raw file through the callback.
    // error: if non-null, receives a human-readable error string on failure.
    static bool read(const QString& path, BatchCb cb, QString* error = nullptr);

    // One-shot helper: read srcPath, build an OOC octree at oocPath.
    // Does NOT show any UI; wrap in a background thread for responsive UIs.
    static bool buildOoc(const QString& srcPath, const QString& oocPath,
                         QString* error = nullptr);

private:
    static bool readLas (const QString& path, BatchCb cb, QString* error);
    static bool readE57 (const QString& path, BatchCb cb, QString* error);
    static bool readPdal(const QString& path, BatchCb cb, QString* error);
};
