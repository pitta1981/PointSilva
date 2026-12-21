#pragma once
#include "CloudReader.h"   // BboxInfo
#include "OocCloud.h"      // OocBuildParams
#include "OocFormat.h"     // OocSourceInfo
#include <QString>
#include <QStringList>
#include <cstdint>
#include <functional>
#include <vector>

class BuildMetrics;

// ─────────────────────────────────────────────────────────────────────────────
//  RustImporter — the memory-safe LAS / E57 import path
// ─────────────────────────────────────────────────────────────────────────────
//
//   A second implementation of the import half of the program, written in
//   Rust (rust/ooc_import): the native LAS reader, the E57 reader and the
//   OOC1 v3 writer with both the in-memory and the streaming octree build.
//   It writes the same files as CloudReader + OocCloud::build/buildStreaming
//   — same layout, same blobs, same sampling seeds — so everything that opens
//   an .ooc is unaffected by which importer produced it.
//
//   The point of having it is memory safety by construction: header fields
//   read from an untrusted file are bounds-checked before they become sizes
//   or offsets, parallel workers get disjoint slices proved by the compiler
//   rather than raw pointers, and a bug fails the import with a message
//   instead of corrupting memory. The C++ path stays in place as the
//   reference implementation and for LAZ, which Rust does not handle.
//
//   Selection, in order of precedence:
//     • setPreferred() — the --importer rust|cpp command-line flag
//     • the OOC_IMPORTER environment variable ("rust" or "cpp")
//     • default: Rust, whenever it was compiled in and handles the format.
namespace RustImporter {

// Built with the Rust importer at all (CMake OOC_RUST_IMPORTER + cargo found).
bool compiledIn();

// Version string of the Rust library, or empty when not compiled in.
QString version();

// The file's format is one the Rust importer handles (.las, .e57).
bool handles(const QString& path);

// Overrides the environment / default choice (command-line flag).
void setPreferred(bool useRust);

// Whether this file should go through the Rust importer.
bool shouldUse(const QString& path);

// Header-only probe for the import dialog: fills the fields of `summary`
// the dialog reads (format, schema, strides, field mask, record format,
// origin; no blobs) and the header bounding box.
bool probe(const QString& path, OocSourceInfo& summary, BboxInfo& bbox, QString* error);

enum class Mode { Auto = 0, InMemory = 1, Streaming = 2 };

struct Result {
    uint64_t points    = 0;
    uint64_t nodes     = 0;
    uint64_t fileBytes = 0;
    bool     streaming = false;
};

// Return false to cancel. Called from worker threads.
using ProgressFn = std::function<bool(int64_t done, int64_t total)>;

// The importer's current phase ("probe sources", "pass 1: read + bin", …),
// called from worker threads each time it moves on. See friendlyImportPhase()
// for the user-facing wording.
using PhaseFn = std::function<void(const QString& phase)>;

// Imports src into dst. `metrics`, when given, is marked at each phase from
// the calling thread; the caller finish()es it.
bool importFile(const QString& src, const QString& dst,
                const OocBuildParams& params, bool storeSourceIndex,
                Mode mode, const ProgressFn& progress,
                BuildMetrics* metrics, Result* result, QString* error,
                const PhaseFn& phase = {});

// ── Merging several sources into one file ────────────────────────────────────
//   LAS / E57 files, or OOC files, → one multi-source .ooc (OocAttrSchema::Multi):
//   one octree over all points in a common frame, each point keeping its
//   source id (Point3f::pad and the front of its attribute record), each
//   source keeping its own header/scan metadata so it can be exported back on
//   its own (CloudWriter, ExportOptions::sourceId). Rust importer only.

struct MergeProbe {
    std::vector<OocSourceInfo> sources;   // per file, as probe() fills them
    std::vector<BboxInfo>      bboxes;    // per file, local to its own origin
    OocSourceInfo              combined;  // schema Multi, combined record layout
    int64_t                    estimatedPoints = 0;
};

// Probes every file (for the import dialog). OOC files cannot be mixed with
// LAS/E57 inputs. False with a message naming the
// file that could not be read.
// The files are probed concurrently (an E57's XML and images make each probe
// slow); `onFile`, when given, is called from the workers after each one.
bool probeMerge(const QStringList& paths, bool storeSourceIndex,
                MergeProbe& out, QString* error,
                const std::function<void(int done, int total)>& onFile = {});

// Merges `srcs` (≥ 1, ≤ kOocMaxSources) into `dst`.
bool mergeFiles(const QStringList& srcs, const QString& dst,
                const OocBuildParams& params, bool storeSourceIndex,
                Mode mode, const ProgressFn& progress,
                BuildMetrics* metrics, Result* result, QString* error,
                const PhaseFn& phase = {});

// ── Adding registered data to an existing file ───────────────────────────────
//   .las / .e57 / .ooc files whose points are already in the target's
//   coordinate system → inserted into the existing .ooc's octree, rewriting
//   only the nodes that change (rust/ooc_import/src/append.rs). The file
//   becomes (or stays) multi-source, one new source per added file. The
//   result replaces `target` atomically, or goes to `output` when that is not
//   empty. Sidecars: .ooc1mask carried over point by point, .ooc1stats and
//   .dens deleted (recomputed on demand), .ooc1sources kept (ids unchanged).
//
//   The caller must not have a PointMask save in flight for `target`, and
//   must reopen the cloud afterwards: node indices and payloads change.

struct AppendResult {
    uint64_t pointsAdded    = 0;
    uint64_t pointsTotal    = 0;
    uint64_t nodesTotal     = 0;
    uint64_t nodesRewritten = 0;
    uint64_t nodesAdded     = 0;
    uint64_t fileBytes      = 0;
    uint64_t deadBytes      = 0;   // unreferenced bytes left in small gaps
    uint64_t obsoleteBytes  = 0;   // obsolete bytes removed by the compaction
    uint32_t sourcesTotal   = 0;
    bool     maskCarried    = false;
};

// Formats appendFiles() takes: .las, .e57 and .ooc.
bool appendHandles(const QString& path);

// transform16: nullptr, or a row-major 4×4 RIGID transformation (world →
// world) applied to the added data first — data aligned to the cloud rather
// than registered beforehand (see rust/ooc_import/src/rigid.rs).
bool appendFiles(const QString& target, const QStringList& srcs, const QString& output,
                 const ProgressFn& progress, AppendResult* result, QString* error,
                 const PhaseFn& phase = {}, const double* transform16 = nullptr);

// ── Removing obsolete data (compaction) ──────────────────────────────────────
//   Updates (adding data) leave old node payloads no node refers to any more;
//   compaction moves the live data into those holes and shortens the file
//   (rust/ooc_import/src/compact.rs). Node indices and point order do not
//   change, so .ooc1mask, .ooc1sources and .dens stay valid as they are;
//   .ooc1stats is keyed on size and mtime (CloudStats::rekeySidecar).
//   With dryRun nothing is written: the figures are those of the plan the
//   compaction would execute. Only OOC1 v3 files can be compacted (`version`).
//   The file is replaced atomically (clone, compact, rename): the caller
//   should reopen the cloud afterwards.

struct CompactResult {
    uint64_t bytesBefore  = 0;
    uint64_t bytesAfter   = 0;   // == bytesBefore: nothing to gain
    uint64_t movedBytes   = 0;
    uint64_t unusedBefore = 0;
    uint64_t unusedAfter  = 0;
    uint32_t version      = 0;
    uint64_t saved() const { return bytesBefore > bytesAfter ? bytesBefore - bytesAfter : 0; }
};

bool compactFile(const QString& path, bool dryRun, CompactResult* result, QString* error,
                 const PhaseFn& phase = {});

} // namespace RustImporter
