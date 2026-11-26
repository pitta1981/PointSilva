#pragma once
#include "OocCloud.h"
#include <QString>
#include <functional>

// ─────────────────────────────────────────────────────────────────────────────
//  CloudWriter — turning a .ooc back into the file it came from
// ─────────────────────────────────────────────────────────────────────────────
//
//   This is the half of "sharing format" that the importer alone cannot
//   demonstrate. A format that stores everything but can never give it back has
//   only moved the data somewhere less useful; the export path is what turns
//   the claim into something testable — import a LAS, export it, compare.
//
//   What it can reconstruct is bounded by what the .ooc actually stores, and
//   the answer is different per source format:
//
//     LAS/LAZ → exact. The attribute record IS the source point record, so
//               every field, including extra bytes and vendor dimensions this
//               code has never parsed, is written back verbatim. The public
//               header and the VLR/EVLR regions are likewise copied byte for
//               byte, with only the fields that MUST change (point counts,
//               offsets, bounding box) recomputed. With the source index
//               stored, record order is restored too and the result can be
//               byte-compared against the original.
//
//     E57    → faithful, not byte-identical. E57 has no fixed record layout to
//               copy verbatim, so points are rebuilt from the canonical field
//               set and the scans from their JSON headers. Values, poses,
//               limits, grid indices and images survive; the physical encoding
//               (scaled-integer quantisation, compression block boundaries,
//               XML element order) is libE57Format's to choose. Vendor
//               extensions present in the archived XML blob are NOT rebuilt —
//               they are preserved in the .ooc but not understood here.
//
//   Both exports are memory-bounded: nothing accumulates the whole cloud.
//
//   A multi-source (merged) file is exported one source at a time: each
//   source's records carry its own LAS record / canonical E57 record behind a
//   small header, and its own metadata blobs, so writing one source back is
//   the single-source export restricted to that source's points.

// ── PointRule — what the viewer's point mask does to an export ───────────────
//   The mask (PointMask) holds what was added to a cloud after import: points
//   hidden, and points labelled with a name and colour (a classification made
//   by hand or by the AI classifier). A rule says which of that goes into an
//   export: hidden points can be left out, and each chosen label is written
//   as a LAS classification code (-1: not written, the point keeps the class
//   it was imported with). The mask is only read, and must not change while
//   the export runs.
class PointMask;
struct PointRule {
    struct Decision { bool keep = true; int cls = -1; };

    const PointMask* mask = nullptr;
    bool    includeHidden = true;
    int16_t classOf[64];                       // label id → LAS class code, -1 = none

    PointRule() { for (auto& c : classOf) c = -1; }
    bool filters() const { return mask && !includeHidden; }
    bool writesClass() const;
    bool active() const { return filters() || writesClass(); }
    // The point `index` of node `node`.
    Decision decide(int node, uint32_t index) const;
};

struct ExportOptions {
    // The mask's hidden points and labels (see PointRule); null: every point
    // as imported. Hidden points left out force octree order for LAS (the
    // stored source index counts the points that are no longer there);
    // classes are written to LAS/LAZ only — E57 has no classification field.
    const PointRule* rule = nullptr;

    // Restore the original record order using the stored source index. Ignored
    // (with a warning) when the file was imported without one — see
    // OocAttr_SourceIndex.
    bool preserveOrder = true;

    // LAS only: write .laz instead. Compression is a second pass over an
    // uncompressed intermediate, so it costs one extra file of temporary disk.
    bool compress = false;

    // Multi-source (merged) files: which source to write back, in its own
    // format, with its own header/scan metadata and only its own points.
    // -1 for an ordinary file. See OocCloud::sources().
    int sourceId = -1;

    // A rigid transformation (row-major 4×4, y = R·x + t) applied to every
    // point in world coordinates — e.g. the inverse of a source's alignment,
    // to write it back as it was before it was aligned. LAS records get X/Y/Z
    // requantised at their own scale under a moved offset (every other byte
    // kept); E57 scans and images get their poses composed with it (records
    // untouched).
    bool   hasTransform = false;
    double transform[16] = {1, 0, 0, 0,  0, 1, 0, 0,  0, 0, 1, 0,  0, 0, 0, 1};

    // Declare this coordinate system (WKT; empty: none) instead of the
    // archived one — for a source written in other coordinates than the
    // ones it was archived in.
    bool    replaceCrs = false;
    QString crsWkt;

    // Where temporary files go (default: next to the output).
    QString tempDir;

    // Called with 0..100. May be null. Called from the calling thread.
    std::function<void(int)> progress;
};

class CloudWriter
{
public:
    // ── Capability queries ───────────────────────────────────────────────────
    //   Asked before offering the action, so the UI can disable an export that
    //   this particular file cannot support rather than failing after the user
    //   has picked a filename.
    //   `sourceId` selects one source of a multi-source file (-1 otherwise);
    //   a merged file as a whole cannot be exported, only its sources.
    static bool canExportLas(const OocCloud& cloud, int sourceId = -1);
    static bool canExportE57(const OocCloud& cloud, int sourceId = -1);

    // One line explaining what this cloud (or this source of it) can and
    // cannot be exported to, and why. Shown in the export dialog.
    static QString describeExportability(const OocCloud& cloud, int sourceId = -1);

    // ── Exports ──────────────────────────────────────────────────────────────
    static bool exportLas(const OocCloud& cloud, const QString& outPath,
                          const ExportOptions& opts = {}, QString* error = nullptr);

    static bool exportE57(const OocCloud& cloud, const QString& outPath,
                          const ExportOptions& opts = {}, QString* error = nullptr);

    // Dispatches on the output extension (.las / .laz / .e57).
    static bool exportTo(const OocCloud& cloud, const QString& outPath,
                         const ExportOptions& opts = {}, QString* error = nullptr);
};
