#pragma once
#include "ICloudSource.h"     // Point3f, NodeDesc, ICloudSource, CloudMetrics
#include "OocFormat.h"        // OocHeader, NodeAttrDesc, OocBlob, OocSourceInfo
#include <QString>
#include <vector>
#include <functional>
#include <cstdint>
#include <cstddef>
#include <cstring>
#include <fstream>
#include <atomic>

class BuildMetrics;   // BuildMetrics.h — optional per-phase timing/memory
struct PtsView;       // OocCloud.cpp — build-time point buffers
struct RawPts;

// Point3f and NodeDesc now live in ICloudSource.h, so that the COPC backend can
// share them; this header still pulls them in for every existing includer.
// The on-disk header, blob directory and attribute descriptors live in
// OocFormat.h, which is the file to read for the format contract itself.

// ── PointSet — points and their attributes, moved as one ─────────────────────
//
//   The octree builder permutes points relentlessly: it samples them, compacts
//   the survivors in place, counting-sorts them into octants and slices the
//   result for its children. Every one of those permutations has to be applied
//   to the attribute bytes too, or a point would end up wearing another point's
//   intensity — a corruption that no assertion downstream would ever catch.
//
//   Binding the two arrays into one object with a shared index is what makes
//   that impossible to get wrong by accident: there is no operation that moves
//   a point without moving its attributes.
//
//   attr is a flat byte array of size() × stride bytes, NOT a vector of
//   records: the stride is a runtime property of the source file (a LAS point
//   record is 20–67 bytes and can carry arbitrary extra bytes), so there is no
//   compile-time record type to hold.
// ── One source of a multi-source file (OocAttrSchema::Multi) ────────────────
//   Parsed from the SRCL blob at load(). `attrStride`, `schema` and friends
//   describe the source's OWN record, which sits at kOocMultiRecordHeader
//   inside every Multi attribute record of that source.
struct OocSourceDesc {
    int             id = 0;
    QString         file;            // file name, as imported
    QString         path;            // absolute path at import time
    OocSourceFormat format = OocSourceFormat::Unknown;
    OocAttrSchema   schema = OocAttrSchema::None;
    uint32_t        attrStride     = 0;   // own record bytes, without source index
    uint32_t        recordStride   = 0;   // stored record: header + own (pad 8) + index
    uint32_t        canonFieldMask = 0;   // CanonicalE57
    uint32_t        lasRecordLen   = 0;   // RawLas
    uint32_t        lasPointFormat = 0;   // RawLas
    bool            hasSourceIndex = false;
    bool            hasCrs         = false;
    uint64_t        pointCount     = 0;   // points of this source in the file
    bool            hasPointCount  = false;
    double          ownOrigin[3] = {0, 0, 0};   // origin a single import would use
    double          bboxMin[3]   = {0, 0, 0};   // world coordinates
    double          bboxMax[3]   = {0, 0, 0};
    bool            hasBbox      = false;
};

// ── OocAttrRecords — index → attribute record, for one node ──────────────────
//   Built by OocCloud::attrRecords() from a node block (nodeAttrView() or
//   loadNodeAttr()). Ordinary files: a fixed stride. Multi-source files: the
//   node's runs, one per source, each at its own stride. Record i belongs to
//   point i of the node either way.
class OocAttrRecords {
public:
    struct Run {
        uint32_t first  = 0;   // first point index of the run
        uint32_t end    = 0;   // one past its last
        uint32_t stride = 0;
        int      source = 0;
        size_t   offset = 0;   // byte offset of its first record in the block
    };

    bool     valid()  const { return ok_; }
    uint32_t count()  const { return count_; }
    uint32_t stride() const { return stride_; }          // 0 for runs
    const std::vector<Run>& runs() const { return runs_; } // empty for fixed stride

    // i < count(); valid() must be true.
    const uint8_t* operator[](uint32_t i) const {
        if (stride_) return base_ + static_cast<size_t>(i) * stride_;
        const Run* r = runs_.data();
        if (runs_.size() > 8) {   // many sources in one node: binary search
            size_t lo = 0, hi = runs_.size() - 1;
            while (lo < hi) { const size_t m = (lo + hi) / 2; if (i < runs_[m].end) hi = m; else lo = m + 1; }
            r += lo;
        } else {
            while (i >= r->end) ++r;
        }
        return base_ + r->offset + static_cast<size_t>(i - r->first) * r->stride;
    }

private:
    friend class OocCloud;
    const uint8_t*   base_   = nullptr;
    uint32_t         count_  = 0;
    uint32_t         stride_ = 0;
    bool             ok_     = false;
    std::vector<Run> runs_;
};

struct PointSet {
    std::vector<Point3f> xyz;
    std::vector<uint8_t> attr;
    uint32_t             stride = 0;   // 0 ⇒ geometry only, attr stays empty

    size_t size()      const { return xyz.size(); }
    bool   empty()     const { return xyz.empty(); }
    bool   hasAttr()   const { return stride != 0; }

    uint8_t*       attrAt(size_t i)       { return attr.data() + i * stride; }
    const uint8_t* attrAt(size_t i) const { return attr.data() + i * stride; }

    void resize(size_t n) {
        xyz.resize(n);
        if (stride) attr.resize(n * stride);
    }
    void reserve(size_t n) {
        xyz.reserve(n);
        if (stride) attr.reserve(n * stride);
    }
    void clear() {
        xyz.clear();
        attr.clear();
    }
    // Releases capacity, not just contents: the builder relies on this to keep
    // a node's working buffers from surviving into the recursion below it.
    void release() {
        std::vector<Point3f> deadP; deadP.swap(xyz);
        std::vector<uint8_t> deadA; deadA.swap(attr);
    }

    // Appends point `i` of `src` (which must share this set's stride).
    void append(const PointSet& src, size_t i) {
        xyz.push_back(src.xyz[i]);
        if (stride) attr.insert(attr.end(), src.attrAt(i), src.attrAt(i) + stride);
    }

    // A detached copy of [begin, begin+count) — the child slice cut out of a
    // counting-sorted parent buffer.
    PointSet slice(size_t begin, size_t count) const {
        PointSet out;
        out.stride = stride;
        out.xyz.assign(xyz.begin() + static_cast<ptrdiff_t>(begin),
                       xyz.begin() + static_cast<ptrdiff_t>(begin + count));
        if (stride)
            out.attr.assign(attr.begin() + static_cast<ptrdiff_t>(begin * stride),
                            attr.begin() + static_cast<ptrdiff_t>((begin + count) * stride));
        return out;
    }

    // Bytes one point occupies in RAM, used by the streaming memory budget.
    uint32_t bytesPerPoint() const {
        return static_cast<uint32_t>(sizeof(Point3f)) + stride;
    }
};

// Values the v1 builder was hard-coded with. A v1 file does not record its
// build parameters, so these are what it must be interpreted with — NOT the
// current defaults, which may since have changed. Reinterpreting an old file
// with new parameters would misdescribe it in the metrics panel and, worse,
// feed a wrong internalMax to any bound derived from it.
static constexpr uint32_t OOC_V1_INTERNAL_MAX = 8000;
static constexpr uint32_t OOC_V1_LEAF_MAX     = 50000;
static constexpr uint32_t OOC_V1_MAX_LEVEL    = 10;

// ── OocBuildParams — the octree's shape, chosen at build time ────────────────
//
//   These govern how points are distributed across the tree. They are a
//   property of the BUILT FILE, not of the binary reading it, so they are
//   serialized into the header (v2+): a file built with leafMax=20000 stays
//   correctly interpretable by a build whose defaults differ.
//
//   None of the three is free: each is bounded on both sides by a constraint
//   that lives in a different part of the system. The derivations below are
//   the rules; the numbers are what those rules evaluate to for a reference
//   workload of N = 1e9 points. Change the workload and the numbers move — the
//   rules do not.
struct OocBuildParams {

    // ── internalMax — points kept as the subsample at each internal node ─────
    //
    //   Bounded BELOW by the node-table allocation. treeNodeBound()'s
    //   consumption bound is 8·(N/internalMax)+9 nodes, and nodes_ is *sized*
    //   to that bound before the parallel phase (it cannot grow later without
    //   invalidating references held by other threads). At 80 B/NodeDesc:
    //
    //       tableBytes ≈ 640 · N / internalMax
    //
    //   Holding that under 128 MiB at N = 1e9 needs internalMax ≥ ~4770.
    //   Note the direction: a SMALLER internalMax inflates the allocation.
    //   This is the constraint most likely to be violated by someone lowering
    //   the value to "keep the coarse levels light".
    //
    //   Bounded ABOVE by the synchronous startup preload. LodManager's
    //   constructor calls preloadTopLevels(2), which loads levels 0..2 —
    //   at most 1+8+64 = 73 internal nodes — before the first frame:
    //
    //       preloadBytes ≈ 73 · internalMax · 16
    //
    //   Keeping that under 16 MiB needs internalMax ≤ ~14400. At the default
    //   it is ~9.3 MB, which is a page-cache hit with mmap and a LASzip
    //   decode with COPC — the latter is what actually sets the ceiling.
    //
    //   Also bounded above, but far more loosely, by rendering: the root is
    //   always part of the LOD cut, and a node of the cut is READ whole even
    //   when only a fraction of it is drawn (LodManager thins at upload time),
    //   so the root should fit the smallest interactive budget, 300k points.
    //   Non-binding at any sane value — see kInteractBudgetFloorPoints below.
    //
    //   ⇒ defensible window ≈ [4770, 14400]. 8000 sits mid-range.
    uint32_t internalMax = 8000;

    // ── leafMax — point ceiling above which a node is subdivided ─────────────
    //
    //   HONEST NOTE: unlike the other two, this default is EMPIRICAL. It is
    //   not derived from any constraint below — it is a chosen granularity for
    //   the LOD refinement step, and it should be re-tuned against measurements
    //   rather than defended from first principles.
    //
    //   What IS derivable are the bounds it must stay inside:
    //
    //   Hard lower bound: leafMax > internalMax. treeNodeBound()'s consumption
    //   bound assumes every internal node consumes exactly internalMax points
    //   ("count > leafMax > internalMax, so the subsample always fills"). If
    //   this is violated the bound stops being an upper bound and the
    //   pre-allocated node table can overflow — the "Node count exceeded
    //   estimate" failure. Enforced by validateBuildParams().
    //
    //   Soft upper bound from refinement cost: descending one level swaps a
    //   parent for up to 8 children, which are READ whole — ~8·leafMax points
    //   at the finest level — however few of them end up drawn. For that step
    //   to be affordable in STILL mode:
    //       8 · leafMax ≤ kMinStillBudget (2e6)  ⇒  leafMax ≤ 250'000.
    //   The default clears this by 5×. It does NOT clear the same test against
    //   the 300k interactive floor (8·50000 = 400k > 300k), so on a low-RAM
    //   machine a drag that descends to the finest level reads more points than
    //   it can draw. That is an I/O cost, not a correctness or coverage
    //   problem: the budget is honoured by thinning each node at upload time
    //   (LodManager::assignTakes), not by refusing to descend. Descent itself
    //   is driven by on-screen need (LodManager::selectCut), so the finest
    //   level IS reached while dragging when the camera is close enough to
    //   genuinely need it.
    uint32_t leafMax = 50000;

    // ── maxLevel — depth cap ─────────────────────────────────────────────────
    //
    //   Bounded BELOW by the depth actually needed to get leaves under leafMax.
    //   Under a uniform distribution that is L ≥ log8(N / leafMax); at
    //   N = 1e9, leafMax = 5e4 that is L ≥ 4.8, so 5. Real data is clustered
    //   and drives some cells deeper, so the surplus over that figure IS the
    //   clustering headroom: each extra level absorbs another 8× local density
    //   concentration. The default leaves 5 such levels (8^5 ≈ 32000×).
    //
    //   Bounded ABOVE by float32 geometry. Node bboxes are float32 and each
    //   level bisects them, so after L levels the cell spans extent/2^L. Once
    //   that approaches the float32 spacing near the coordinates themselves
    //   (~2^-24 of their magnitude) the midpoint test stops discriminating and
    //   deeper levels cannot separate anything ⇒ L ≲ 24.
    //
    //   It does NOT meaningfully affect the node-table allocation: raising it
    //   grows treeNodeBound()'s structural term Σ8^k, but that term is the
    //   min() loser against the consumption bound for any realistic N.
    //
    //   ⇒ defensible window ≈ [5, 24] for a billion-point cloud. 10 is
    //   deliberately mid-range rather than minimal: the cost of excess depth
    //   is nil (see above), the cost of too little is unsplittable mega-leaves.
    uint32_t maxLevel = 10;

    // The v1 builder's fixed configuration, for interpreting legacy files.
    static OocBuildParams v1Defaults() {
        return OocBuildParams{ OOC_V1_INTERNAL_MAX, OOC_V1_LEAF_MAX, OOC_V1_MAX_LEVEL };
    }
};

// Smallest draw budget the LOD engine can ever run with — LodManager clamps the
// interactive budget to this floor. Mirrored here (rather than included from
// LodManager) only so the bound above can be stated where the parameter it
// constrains is defined; validateBuildParams() checks against it.
static constexpr uint32_t kInteractBudgetFloorPoints = 300'000;

// ── Main class ───────────────────────────────────────────────────────────────
//   Native backend: points are stored pre-decoded, so a node payload is a
//   memcpy (or, when mmap'd, no copy at all). See CopcCloud for the standard
//   -format alternative that trades this for zero import cost.
class OocCloud : public ICloudSource {
public:
    OocCloud() = default;
    ~OocCloud() override;

    // Non-copyable (holds mmap handle) — also enforced by ICloudSource.
    OocCloud(const OocCloud&)            = delete;
    OocCloud& operator=(const OocCloud&) = delete;

    // Rejects parameter sets the builder cannot honour. `why` is filled with a
    // message stating the CONSEQUENCE of the violation, not merely that a
    // range was missed — the caller shows it to a user who has to choose a
    // different number and needs to know which way to move.
    static bool validateBuildParams(const OocBuildParams& p, QString* why);

    // Build an OOC file from an in-memory point set (suitable for ≤~100M pts).
    // pts is consumed (moved/sorted internally).
    // Fails if `params` does not pass validateBuildParams().
    //
    // `src` carries everything needed to make the output lossless: the origin
    // the coordinates were shifted by, the attribute schema and stride, and the
    // verbatim source metadata blobs. Passing a default-constructed OocSourceInfo
    // produces a geometry-only v3 file — still readable, simply not shareable
    // back to the source format.
    bool build(const QString& outPath, PointSet pts,
               const OocBuildParams& params = {},
               const OocSourceInfo& src = {});

    // Streaming build for files too large to fit in RAM.
    // readerFn streams all points through a BatchCb; it is called exactly once.
    // bmin/bmax must be the world-space bounding box of the streamed coordinates
    // (use CloudReader::peekBbox to obtain them cheaply from file headers).
    // The top of the tree is planned from point counts; points are binned into
    // temporary piece files (on the same filesystem as outPath) that each fit
    // the memory budget, and every piece is then built in memory. The nodes
    // above the pieces take their samples from them — see the comment above
    // buildStreaming in OocCloud.cpp.
    //
    // The batches handed to BatchCb must carry a stride equal to
    // src.attrRecordStride(); a mismatch aborts the build rather than writing a
    // file whose attribute records are silently misaligned.
    //
    // `decode`, when given, must rebuild the Point3f of `n` attribute records
    // (`stride` bytes apart) bit-exactly as the reader emitted it — see
    // CloudReader::pointDecoder. The piece files then hold only the attribute
    // record, not the point as well: on a LAS with 26-byte records that is 38%
    // fewer bytes written in pass 1 and read back in pass 2, and once the
    // build is I/O-bound those bytes ARE its running time. The builder checks
    // the decoder against the reader's own points and refuses to use one that
    // disagrees.
    using BatchCb = std::function<void(PointSet&&, int64_t)>;
    using PointDecoder = std::function<void(const uint8_t* recs, uint32_t stride,
                                            size_t n, Point3f* out)>;
    //
    // `prescan`, when given, streams every point's POSITION once before pass
    // 1, at the cost of a read and nothing else (see CloudReader::prescan;
    // offered only where re-reading the source is cheap, i.e. uncompressed
    // LAS). The builder counts the points of each region from it and bins
    // pass 1 straight into pieces that already fit the memory budget, so no
    // sector ever has to be split on disk — on a skewed 1.28 B-point survey
    // that split rewrote 35 GB, the single largest write after the output.
    // Without it, pass 1 bins into 64 fixed sectors and only the ones that do
    // not fit are counted and split, once each.
    using PointsCb  = std::function<void(const Point3f* pts, size_t n)>;
    using PrescanFn = std::function<bool(const PointsCb&)>;
    bool buildStreaming(const QString& outPath,
                        const float bmin[3], const float bmax[3],
                        std::function<bool(BatchCb, QString*)> readerFn,
                        QString* error = nullptr,
                        const OocBuildParams& params = {},
                        const OocSourceInfo& src = {},
                        PointDecoder decode = {},
                        PrescanFn prescan = {});

    // Optional: when set, build()/buildStreaming() mark the start of each of
    // their phases on it (see BuildMetrics). Not owned; must outlive the build.
    // The builder only marks phases — the caller calls finish() when it is done.
    void setMetrics(BuildMetrics* m) { buildMetrics_ = m; }

    // Load only the node metadata (cheap, called at startup).
    bool load(const QString& path);

    // Thread-safe: uses mmap if available, else opens its own file handle.
    bool loadNodeData(int nodeIdx, std::vector<Point3f>& out) const override;

    // Zero-copy: direct pointer into the memory-mapped file.
    // Valid for the lifetime of this OocCloud. nullptr if not mmap'd.
    const Point3f* nodeDataView(int nodeIdx) const override;
    bool           isMapped() const override { return mappedFile_ != nullptr && readMode_ != ReadMode::Pread; }

    // Re-advises the mapping between MADV_SEQUENTIAL and the MADV_RANDOM
    // default. Both the point payload and the attribute blocks live in this
    // one mapping, so a single call covers loadNodeData/nodeDataView and
    // loadNodeAttr/nodeAttrView alike. See ICloudSource::adviseSequentialScan.
    void adviseSequentialScan(bool on) const override;
    void prefetchNode(int nodeIdx) const override;

    const float* globalBmin()  const override { return hdr_.globalBmin; }
    const float* globalBmax()  const override { return hdr_.globalBmax; }
    uint64_t     totalPoints() const override { return hdr_.totalPoints; }

    const char*  backendName()   const override { return "OOC1"; }
    uint64_t     storageBytes()  const override;
    QString      formatDetails() const override;

    // nodeCount(), node(), parentOf() and nodeDataCount() come from
    // ICloudSource, which owns the nodes_ / parentOf_ arrays.

    // Parameters the LOADED file was built with (v1 files report the historical
    // values, not the current defaults). Meaningful only after load(); during a
    // build it holds the parameters being applied.
    const OocBuildParams& buildParams() const { return params_; }

    // ── v3: archive payload ──────────────────────────────────────────────────
    //
    //   None of this is touched by the rendering path. It exists so a .ooc can
    //   be handed to someone else and turned back into the file it came from.

    // World coordinates = local coordinates + origin(). Zero for v1/v2 files,
    // whose origin was never recorded — see OocHeader::originX.
    const double* origin() const override { return origin_; }

    OocAttrSchema   attrSchema()   const { return static_cast<OocAttrSchema>(hdr_.attrSchema); }
    OocSourceFormat sourceFormat() const { return static_cast<OocSourceFormat>(hdr_.sourceFormat); }

    // Bytes per attribute record, INCLUDING the trailing source index when
    // present. 0 when the file stores no attributes.
    uint32_t attrStride()     const { return hdr_.attrStride; }
    bool     hasAttributes()  const { return hdr_.attrStride != 0 && !attrNodes_.empty(); }
    uint32_t canonFieldMask() const { return hdr_.canonFieldMask; }

    // RawLas only: the source point data record format and length. The stored
    // record is that format's, verbatim, so an exporter needs no interpretation.
    uint32_t lasPointFormat() const { return hdr_.sourcePointFormat; }
    uint32_t lasRecordLen()   const { return hdr_.sourcePointRecLen; }

    // True when every attribute record ends with the point's index in the
    // source file, i.e. when an export can restore the original record order.
    bool hasSourceIndex() const { return (hdr_.attrFlags & OocAttr_SourceIndex) != 0; }

    // Byte offset of the source index inside an attribute record (== the
    // schema's own record length), or -1 when absent. Single-source files
    // only: in a multi-source file it depends on the source (recordStride - 8).
    int sourceIndexOffset() const {
        return hasSourceIndex() && !hasSourceRuns() ? static_cast<int>(hdr_.attrStride) - 8 : -1;
    }

    // Attribute block for one node: attrStride() bytes per point, in the same
    // order as the node's Point3f payload — attribute i belongs to point i.
    // Returns false when the file has no attributes.
    bool loadNodeAttr(int nodeIdx, std::vector<uint8_t>& out) const;

    // Zero-copy equivalent; nullptr when not mmap'd or no attributes stored.
    const uint8_t* nodeAttrView(int nodeIdx) const;

    // Byte size of a node's attribute block.
    uint64_t nodeAttrBytes(int nodeIdx) const;

    // Index → record over a block returned by nodeAttrView()/loadNodeAttr()
    // for the same node. Use this rather than `block + i * attrStride()`,
    // which is wrong for multi-source files. Invalid (valid() == false) for a
    // block that does not match the node.
    OocAttrRecords attrRecords(int nodeIdx, const uint8_t* block) const;

    // Multi-source files: node blocks are per-source runs (OocAttr_SourceRuns).
    bool hasSourceRuns() const { return (hdr_.attrFlags & OocAttr_SourceRuns) != 0; }

    // ── Source metadata blobs ────────────────────────────────────────────────
    //
    //   Verbatim regions of the source file (LAS public header, VLRs, EVLRs,
    //   E57 XML…) plus the JSON descriptions this importer generated. See
    //   OocBlobTag.
    //
    //   Only the DIRECTORY is read at load(); payloads are fetched on first
    //   access and cached. Most blobs are kilobytes, but the embedded E57
    //   photographs are not — a survey with twenty high-resolution images would
    //   otherwise cost hundreds of megabytes on every open, including the opens
    //   that only ever draw the cloud.
    const std::vector<OocBlobEntry>& blobDirectory() const { return blobDir_; }

    // Payload of the first blob with this tag (and, when `flags` is given, this
    // sub-index), or an empty QByteArray.
    QByteArray blob(uint32_t tag, int flags = -1) const;

    // CRS as WKT, empty when the source carried none. For a multi-source
    // file: the CRS all sources agree on, or empty when they disagree (each
    // source's own is sourceCrsWkt()).
    QString crsWkt() const;

    // ── Multi-source files ───────────────────────────────────────────────────
    //   A file merged from several LAS/E57 sources (see OocFormat.h, "Multi-
    //   source files"). Each point's source id is both in Point3f::pad and at
    //   offset 0 of its attribute record (u16).
    bool isMultiSource() const {
        return attrSchema() == OocAttrSchema::Multi && !sources_.empty();
    }
    // 0 for an ordinary single-source file.
    int  sourceCount() const { return static_cast<int>(sources_.size()); }
    const std::vector<OocSourceDesc>& sources() const { return sources_; }
    const OocSourceDesc* source(int id) const {
        return (id >= 0 && id < sourceCount()) ? &sources_[static_cast<size_t>(id)] : nullptr;
    }
    // Source id of an attribute record of this file (Multi only, else 0).
    static int recordSourceId(const uint8_t* rec) {
        uint16_t v; std::memcpy(&v, rec, 2); return v;
    }
    // Payload of a blob that belongs to source `id` (its LAS header, E57 scan
    // table, image `sub`, ...); `sub` < 0 = the first one with that tag.
    QByteArray sourceBlob(int id, uint32_t tag, int sub = -1) const;
    QString    sourceCrsWkt(int id) const;

private:
    // Recursive builder: writes node data to the output file immediately, frees
    // RAM. Safe to call concurrently on disjoint subtrees. Returns false on
    // I/O error.
    // Both overloads consume `pts` (released on return).
    bool buildNode(PointSet& pts,
                   const float bmin[3], const float bmax[3],
                   int level, int selfIdx);
    bool buildNode(RawPts& pts,
                   const float bmin[3], const float bmax[3],
                   int level, int selfIdx);

    // Shared body of the two buildNode overloads: makes sure an OpenMP team
    // exists, then runs buildRange over the whole of `pts`.
    bool buildTree(const PtsView& pts, const PtsView& scratch, size_t count,
                   const float bmin[3], const float bmax[3],
                   int level, int selfIdx);

    // The recursion proper. The node's points are src[begin, begin+count);
    // survivors are partitioned into dst[begin, ...) and the children recurse
    // with the two buffers swapped, so a whole subtree runs in two
    // preallocated arrays without allocating or copying per level.
    bool buildRange(const PtsView& src, const PtsView& dst,
                    size_t begin, size_t count,
                    const float bmin[3], const float bmax[3],
                    int level, int selfIdx);

    // Emits one node's payload: Point3f block into the point region, attribute
    // block into the attribute region, and records both locations. Shared by
    // buildNode and the streaming skeleton assembly so the two cannot drift.
    bool writeNodePayload(int selfIdx, PointSet& data);   // also clears `data`
    bool writeNodePayload(int selfIdx, const Point3f* xyz, const uint8_t* attr, size_t n);

    // Common tail of build()/buildStreaming(): appends the blob payload and its
    // directory, then rewrites the header, node table and attribute table over
    // the region reserved for them. Leaves the output closed.
    bool finalizeOutput(const QString& outPath, QString* error);

    // Fills hdr_ and the attribute/blob bookkeeping from `src`. Called before
    // the node bound is known, so it does not touch file offsets.
    void beginOutput(const OocSourceInfo& src, uint64_t totalPoints,
                     const float bmin[3], const float bmax[3]);

    // Splits the file past `dataBase` into a point region and an attribute
    // region and points the two write cursors at them. Called right after
    // openOutput(), once the node table's reserved size is known.
    void reserveRegions(uint64_t dataBase, uint64_t totalPoints);

    // Byte size of the reserved metadata block (header + node table + attribute
    // table), 64-byte aligned. This is where the point payload starts.
    uint64_t metadataBlockBytes(uint64_t maxNodes) const;

    // path_ and nodes_ are inherited from ICloudSource.
    OocHeader              hdr_{};

    // ── v3 archive state ─────────────────────────────────────────────────────
    //   attrNodes_ is parallel to nodes_ and is allocated with it, so a node
    //   index addresses both tables. Empty when the file stores no attributes.
    std::vector<NodeAttrDesc> attrNodes_;

    // Written by the builder (blobs_ holds the payloads to emit); read back by
    // load() as a directory only, with payloads faulted in through blobCache_.
    std::vector<OocBlob>      blobs_;
    std::vector<OocBlobEntry> blobDir_;
    mutable std::vector<QByteArray> blobCache_;   // parallel to blobDir_
    mutable std::vector<bool>       blobCached_;
    QByteArray blobPayload(size_t dirIndex) const;   // cached read of blobDir_[i]

    std::vector<OocSourceDesc> sources_;   // multi-source files only (SRCL)
    void parseSourceList();

    double                    origin_[3] = {0.0, 0.0, 0.0};
    uint32_t                  attrStride_ = 0;   // build-time mirror of hdr_.attrStride

    // Set at the top of build()/buildStreaming() and read by buildNode() and
    // the node-bound computation; refilled from the header by load(). Held as
    // state rather than threaded through buildNode()'s recursion, which is
    // already re-entered concurrently by sibling subtrees — it is written once
    // before any builder thread starts and only read thereafter.
    OocBuildParams         params_{};
    BuildMetrics*          buildMetrics_ = nullptr;   // see setMetrics(); null = off
    // buildStreaming only: set when the piece files hold the attribute record
    // alone, and the point is rebuilt from it on reload (see PointDecoder).
    PointDecoder           spillDecode_;

    // ── Build-time output state (valid only during build()/buildStreaming()) ──
    // The payload is written through a raw positional handle rather than a
    // std::ofstream: many builder threads emit node payloads at once, and
    // pwrite / WriteFile-with-offset let each target a disjoint byte range
    // without sharing a seek cursor. An ofstream would force a mutex held
    // across the write itself, which serializes the whole build.
#ifdef _WIN32
    void* outHandle_ = nullptr;   // HANDLE; nullptr when closed
#else
    int   outFd_     = -1;
#endif
    bool openOutput(const QString& path, uint64_t reserveBytes, QString* error);
    void closeOutput();
    bool writeAt(uint64_t offset, const void* data, size_t bytes) const;

    // Bump allocators for output byte ranges: a thread claims its slice with one
    // fetch_add, then writes outside any lock.
    //
    //   Points and attributes get SEPARATE cursors, and therefore separate
    //   contiguous regions of the file, rather than one cursor interleaving them
    //   node by node. Interleaving would scatter the render payload across the
    //   attribute blocks, so every page the LOD traversal faults in would drag
    //   along attribute bytes it never reads — the whole point of keeping the
    //   two streams apart. Sizing the regions up front is possible because the
    //   octree is a partition: exactly totalPoints points get written.
    std::atomic<uint64_t> buildWriteOffset_{0};
    std::atomic<uint64_t> attrWriteOffset_{0};
    uint64_t              attrRegionEnd_ = 0;   // first byte past the attr region

    // Bump allocator for node indices. nodes_ is pre-sized to the upper bound
    // before the parallel phase starts, so handing out an index needs no lock
    // and no reallocation can invalidate a concurrently held reference.
    // Returns -1 (and latches buildFailed_) if the bound was exceeded.
    std::atomic<uint32_t> nodeCursor_{0};
    std::atomic<bool>     buildFailed_{false};
    int newNode(int level, const float bmin[3], const float bmax[3]);

    // Memory-mapped file handle (set by load(), released by destructor/next load).
    void*  mappedFile_ = nullptr;
    size_t mappedSize_ = 0;
    // How node payloads reach memory on a cold read (set in mapFile, see the
    // measurements there; OOC_READ_MODE overrides). Mmap = page faults +
    // MADV_WILLNEED; RdAdvise = page faults, read-ahead via F_RDADVISE on
    // readFd_ (macOS default); Pread = explicit pread() per node into the
    // caller's buffer (no zero-copy), read-ahead via F_RDADVISE.
    enum class ReadMode { Mmap, RdAdvise, Pread };
    ReadMode readMode_ = ReadMode::Mmap;
    int      readFd_   = -1;
#ifdef _WIN32
    void*  mapObject_  = nullptr; // HANDLE to the Windows file-mapping object
#endif

    void unmapFile();
    bool mapFile(const QString& path);

    // parentOf_ (parent index per node, -1 for root) is inherited from
    // ICloudSource and filled in O(N) during load().
};
