#pragma once
#include "OocCloud.h"
#include "OocFormat.h"
#include <QString>
#include <functional>
#include <vector>

class BuildMetrics;

// ── BatchCb ────────────────────────────────────────────────────────────────
//   Callback fired by the reader for each batch of decoded points.
//   Arguments: (batch moved in, totalPointsInFile).
//   totalPoints may be 0 during the first call if the format does not
//   expose a count upfront.
//
//   The batch is a PointSet, not a bare point array: when read() is given an
//   OocSourceInfo describing an attribute schema, every point arrives with its
//   attribute record attached and the two can no longer be separated by
//   accident. batch.stride is always equal to src.attrRecordStride().
using BatchCb = std::function<void(PointSet&&, int64_t)>;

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
//     .laz          via laz-perf (bundled) or PDAL
//     .e57          requires libE57Format ≥ 3 (cmake -DHAVE_E57)
//
//   Memory note: read() accumulates nothing; the BatchCb receives points in
//   batches and is responsible for storing them.
//   buildOoc() accumulates everything in RAM → budget = nPoints × (16 + stride).
class CloudReader
{
public:
    // Returns true if the file's extension is supported (compile-time flags apply).
    static bool canRead(const QString& path);

    // Read bounding-box metadata from the file header only (no point data).
    // Fast even for multi-GB files. Returns valid=false if the format or
    // file header does not carry reliable bbox data.
    static BboxInfo peekBbox(const QString& path);

    // ── probeSource ──────────────────────────────────────────────────────────
    //
    //   Everything needed to import this file WITHOUT losing anything: the
    //   local origin, the per-point attribute schema and its stride, and the
    //   source's own metadata captured as blobs (LAS public header / VLRs /
    //   EVLRs verbatim, E57 XML verbatim plus a JSON projection of the scan and
    //   image headers, CRS as WKT).
    //
    //   Reads headers and metadata only — no point data — so it is cheap on any
    //   file size. The result is handed to both read() and the OocCloud builder,
    //   which is what keeps the stride the reader emits and the stride the file
    //   declares the same number by construction.
    //
    //   `storeSourceIndex` appends each point's index in the source file to its
    //   attribute record (+8 B/point), which is what lets an export restore the
    //   original record order exactly.
    //
    //   On an unsupported or unreadable file the result has
    //   format == Unknown and schema == None; importing it then produces a
    //   geometry-only .ooc rather than failing.
    static OocSourceInfo probeSource(const QString& path,
                                     bool storeSourceIndex = false);

    // Changes the source-index choice on an already-probed OocSourceInfo.
    //
    // Not a plain assignment to the field: the attribute-schema blob written
    // into the .ooc spells out the record layout, and the trailing source index
    // is part of that layout. Setting the flag without regenerating the blob
    // would ship a file whose own description of its records is wrong — the
    // single worst failure mode for an archive format, because everything still
    // appears to work until someone else's tool reads it.
    static void setStoreSourceIndex(OocSourceInfo& src, bool on);

    // Decide whether an import of this size should stream (bounded peak RAM,
    // one read pass + per-sector rebuild) or accumulate all points in memory
    // (simpler, faster, but needs estimatedPoints × (16 + stride) bytes at once).
    // Compares the in-memory footprint against currently available system
    // memory (with a safety margin for OS/other apps and build overhead);
    // falls back to a fixed conservative threshold if that query fails.
    //
    // bytesPerPoint defaults to sizeof(Point3f); pass
    // 16 + src.attrRecordStride() when importing with attributes, or a large
    // attribute stride will silently blow the estimate it is meant to guard.
    static bool shouldUseStreaming(const BboxInfo& bbox,
                                   uint32_t bytesPerPoint = sizeof(Point3f));

    // Currently available (not just total) physical memory, in bytes.
    // Returns -1 if the platform query fails.
    static int64_t availableSystemMemoryBytes();

    // Like availableSystemMemoryBytes(), but also counting the file cache the
    // kernel can drop on demand. On macOS the conservative figure leaves out
    // ACTIVE file pages, and right after the streaming build has written tens
    // of GB of sector files those are most of the RAM: the pass-2 budget came
    // out at 2.2 GB on an idle 16 GB machine, which split three times more
    // data on disk than necessary. Elsewhere the two are the same figure
    // (Linux MemAvailable and Windows ullAvailPhys already count the cache).
    // Used for budgets that already carry their own 2× peak accounting.
    static int64_t reclaimableSystemMemoryBytes();

    // Stream all points from a raw file through the callback.
    // `src` must come from probeSource() for the same path; a default-
    // constructed one yields geometry-only batches (stride 0), which is the
    // pre-v3 behaviour and all a benchmark or a preview needs.
    // error: if non-null, receives a human-readable error string on failure.
    static bool read(const QString& path, const OocSourceInfo& src,
                     BatchCb cb, QString* error = nullptr);

    // Geometry-only convenience overload.
    static bool read(const QString& path, BatchCb cb, QString* error = nullptr) {
        return read(path, OocSourceInfo{}, std::move(cb), error);
    }

    // One-shot helper: read srcPath, build an OOC octree at oocPath.
    // Does NOT show any UI; wrap in a background thread for responsive UIs.
    // `params` shapes the octree and is recorded in the output file; see
    // OocBuildParams in OocCloud.h for what each field costs.
    // `src` carries the source metadata; pass probeSource(srcPath, …) to get a
    // lossless file, or {} for a geometry-only one.
    // `metrics`, when given, receives the "read" phase and — through
    // OocCloud::setMetrics — every phase of the build; the caller finish()es it.
    // Rebuilds a point from its stored attribute record exactly as read()
    // emits it, for OocCloud::buildStreaming's compact spill. Empty when the
    // source's records do not carry the whole point (anything but LAS/LAZ
    // with raw records): the builder then keeps the point in the spill too.
    static OocCloud::PointDecoder pointDecoder(const QString& path, const OocSourceInfo& src);

    // A cheap second read of the source's point positions, for
    // OocCloud::buildStreaming's planning pass: the same points read()
    // emits, without attributes. Only for uncompressed LAS, where it runs at
    // disk speed; empty elsewhere (decompressing LAZ or E57 twice would cost
    // more than the on-disk split it saves).
    static OocCloud::PrescanFn prescan(const QString& path, const OocSourceInfo& src);

    static bool buildOoc(const QString& srcPath, const QString& oocPath,
                         QString* error = nullptr,
                         const OocBuildParams& params = {},
                         const OocSourceInfo& src = {},
                         BuildMetrics* metrics = nullptr);

    // ── Shared point-decoding helpers ────────────────────────────────────────
    //   Also used by CopcCloud, which decodes LAS records directly out of LAZ
    //   chunks instead of going through read(). Sharing them is what makes a
    //   cloud look identical whether it was imported to .ooc or opened as COPC
    //   — a prerequisite for the two backends being comparable at all.

    // Blue → green → red ramp over t ∈ [0,1], used when a file has no colour.
    static void colorFromElevation(float t, uint8_t& r, uint8_t& g, uint8_t& b);

    // 16-bit → 8-bit colour, tolerating writers that store 0-255 in a uint16.
    static uint8_t rgb16to8(uint16_t v);

    // Byte offset of the first colour channel inside a LAS point record for
    // the given point data record format; -1 when the format has no colour.
    static int rgbRecordOffset(uint8_t pointFormat);

private:
    static bool readLas (const QString& path, const OocSourceInfo& src, BatchCb cb, QString* error);
    static bool readLaz (const QString& path, const OocSourceInfo& src, BatchCb cb, QString* error);
    static bool readE57 (const QString& path, const OocSourceInfo& src, BatchCb cb, QString* error);
    static bool readPdal(const QString& path, const OocSourceInfo& src, BatchCb cb, QString* error);

    static OocSourceInfo probeLas(const QString& path, bool storeSourceIndex);
    static OocSourceInfo probeE57(const QString& path, bool storeSourceIndex);
};
