#pragma once
#include "ICloudSource.h"
#include "DensityMap.h"
#include "PointMask.h"
#include "AttrColoring.h"
#include "SourceState.h"
#include <QObject>
#include <QElapsedTimer>
#include <QTimer>
#include <QThreadPool>
#include <algorithm>
#include <array>
#include <unordered_map>
#include <memory>
#include <vector>
#include <vtkSmartPointer.h>
#include <vtkActor.h>
#include <vtkPolyDataMapper.h>

class vtkRenderer;

// ── LodManager ───────────────────────────────────────────────────────────────
//   Renders the visible octree nodes as a SINGLE actor (one draw call).
//   All cached visible nodes are merged into one vtkPolyData per frame;
//   the merge only happens when what has to be drawn actually changes.
//
//   Each frame is decided in two metadata-only stages, before any point is
//   read and any VTK array is allocated:
//     selectCut()   how deep to walk the octree in each part of the view —
//                   down to the level whose stored point count best matches
//                   what the node's on-screen footprint actually needs.
//     assignTakes() how far the total exceeds the point budget, and therefore
//                   how many points each node gets, favouring nearby nodes.
//
//   Two LOD modes:
//     • Still   : target spacing as set, max stillBudget() points (configurable,
//       defaults to a value derived from available system RAM).
//     • Interact: spacing × kInteractSpacingMul, max interactBudget() points
//       (scales down from the still budget).
//       Call setInteracting(true) on drag start, setInteracting(false) on release.
class LodManager : public QObject
{
    Q_OBJECT
public:
    LodManager(ICloudSource* cloud, vtkRenderer* renderer, QObject* parent = nullptr);
    ~LodManager() override;

    // Call whenever the camera changes (both during drag and after still).
    void updateScene();

    // Switch between drag LOD and full-quality LOD.
    void setInteracting(bool on) {
        if (interacting_ == on) return;
        interacting_ = on;
        lastSignature_.clear();
        interactClock_.invalidate();   // the first frame of a drag is never throttled
    }
    bool interacting() const { return interacting_; }

    // ── Point budgets ─────────────────────────────────────────────────────────
    //   Max points drawn in "still" (settled camera) mode. The interact-mode
    //   budget (used while dragging the camera) scales down from this one —
    //   see stillBudgetChanged().
    void    setStillBudget(int64_t pts);
    int64_t stillBudget()    const { return stillBudget_; }
    int64_t interactBudget() const { return interactBudget_; }

    // Suggests a still-mode point budget from currently available system RAM
    // (see CloudReader::availableSystemMemoryBytes()), so the out-of-the-box
    // limit scales with the machine instead of being a fixed constant.
    // Falls back to a conservative fixed value if the OS memory query fails.
    static int64_t suggestStillBudget();

    // Rgb        the colour baked into each point at import (source RGB, or an
    //            elevation ramp the importer used as a fallback when the file
    //            had none).
    // Elevation  recoloured live by height (Z), independent of what is baked
    //            into the point — works for any cloud, no attributes needed.
    // Density    see DensityMap.
    // Attribute  a per-point field read from the archive stream (see
    //            AttrColoring.h); only meaningful for an OocCloud imported
    //            with attributes — see setAttributeColorMode().
    // Source     multi-source files: a user-chosen colour per source file, from
    //            Point3f::pad — no attribute stream involved (see setSourcePalette()).
    enum class ColorMode { Rgb, Elevation, Density, Attribute, Source };
    void setColorMode(ColorMode m, DensityMap* dm = nullptr);

    // Switches to Attribute mode, colouring by `field`. Safe to call whether
    // or not the loaded cloud actually carries `field` — if it doesn't (or
    // isn't an OocCloud at all), rendering falls back to Rgb per node rather
    // than showing wrong data. Callers driving a UI should still gate the
    // available choices with attrFieldAvailable() so the menu is honest about
    // what the loaded file supports.
    void setAttributeColorMode(AttrField field);
    ColorMode colorMode() const { return colorMode_; }

    // ── Per-source view state (multi-source files) ───────────────────────────
    //   A source switched off is not drawn at all: its points are skipped the
    //   same way hidden ones are, and the budget is spent on what remains.
    //   Both are no-ops on a file without sources (pad is 0 there, and the
    //   filter is only consulted when some source is actually off).
    void setSourceVisibility(const SourceMask::Bits& visible);
    void setSourcePalette(const std::array<std::array<uint8_t, 3>, 256>& palette);
    // Source mode on ANY cloud (a single-source one has every pad at 0, so
    // palette[0] tints the whole cloud): the alignment overlay uses it.
    void setSourcePaletteAlways(bool on) { paletteAlways_ = on; lastSignature_.clear(); }

    // Set the point-flag overlay.  Pass nullptr to disable masking.
    // Call maskChanged() after any PointMask modification to force a rebuild.
    void setPointMask(PointMask* mask);
    void maskChanged();

    // ── Per-point colour overlay ─────────────────────────────────────────────
    //   Recolours specific points (e.g. AI classification results) without
    //   adding any geometry: rebuildCloud() looks up only the points the LOD
    //   cut is already drawing, so frame cost and GPU memory follow the point
    //   budget, never the size of the overlay.
    //   Priority: user label > overlay > colour mode.  Hidden points stay
    //   hidden.  Pass nullptr to remove the overlay.
    struct ColorOverlay {
        struct NodeEntries {
            std::vector<uint32_t> idx;      // local point indices, sorted, unique
            std::vector<uint8_t>  colour;   // palette index, parallel to idx
        };
        std::unordered_map<int, NodeEntries>    byNode;
        std::array<std::array<uint8_t, 3>, 256> palette{};
    };
    void setColorOverlay(std::shared_ptr<const ColorOverlay> overlay);

    // ── Target on-screen point spacing ───────────────────────────────────────
    //   The single quality knob: how far apart, in PIXELS, two rendered points
    //   should ideally land on screen. It is what turns a node's projected area
    //   into an absolute "how many points does this node actually need?" figure
    //   (see selectCut()), so it drives both how deep the octree cut goes and
    //   how the budget is shared out. Lower = denser = more points.
    void  setTargetSpacingPx(float px) { targetSpacingPx_ = std::max(0.1f, px); }
    float targetSpacingPx() const { return targetSpacingPx_; }
    int   visibleNodes()  const { return visibleCount_; }
    int   visiblePoints() const { return visiblePoints_; }

    // ── Octree bounding-box overlay ──────────────────────────────────────────
    //   Draws the AABB of the octree nodes covering the current view, coloured
    //   red → orange → yellow → green by the fraction of that node's available
    //   points that are actually on screen (red = nothing of that node shown).
    //   Off by default; costs one small wireframe actor while enabled.
    void setShowNodeBoxes(bool on);
    bool showNodeBoxes() const { return showBoxes_; }

    // Summary of the last box overlay build (for the status bar).
    struct BoxStats {
        int     boxes        = 0;   // wireframe boxes drawn
        int     drawnNodes   = 0;   // boxes whose node contributes points
        int     emptyNodes   = 0;   // boxes with zero displayed points (red)
        int64_t shownPoints  = 0;   // points actually rendered in the view
        int64_t availPoints  = 0;   // points the octree holds under that view
        float   ratio        = 0.f; // shownPoints / availPoints
        int     minLevel     = 0;   // coarsest / finest LOD level in the cut
        int     maxLevel     = 0;
    };
    const BoxStats& boxStats() const { return boxStats_; }

    // Shared red→orange→yellow→green ramp (t in [0,1]); used by the overlay and
    // by the status bar so both speak the same colour language.
    static void ratioColor(float ratio, unsigned char rgb[3]);

    // ── Placement (alignment views) ──────────────────────────────────────────
    //   A rigid transform from this cloud's local frame to the scene's (row-
    //   major 4×4), for drawing a second cloud where an alignment puts it. The
    //   LOD keeps working in the cloud's own frame: the camera is taken into
    //   it, not the points out of it. nullptr = identity (the default).
    void setModelMatrix(const double* rowMajor16);

    // Extra bounds (scene frame) the camera clipping range must also cover:
    // with several clouds in one renderer every manager sets the clipping
    // range, and each must leave room for all of them. Empty box = none.
    void setSceneBounds(const double b[6]);

    // Point data for a resolved node (nullptr if not yet loaded).
    // Used by MainWindow to build the lasso-selection highlight.
    // When the file is mmap'd the returned pointer is into mapped memory;
    // when not, it points into the fallback vector cache. Either way it must
    // not be retained across frames — see nodePoints().
    const Point3f* getNodeData(int nodeIdx, uint32_t& countOut) const;

private:
    // ── Per-frame camera state ───────────────────────────────────────────────
    //   Everything the metadata-only evaluation needs to turn a node's AABB
    //   into an on-screen footprint. Filled once per updateScene() so no node
    //   has to re-query VTK.
    struct ViewInfo {
        double camPos[3]   = { 0, 0, 0 };
        double focalPx     = 1.0;     // FOV expressed as a focal length in pixels
        float  vpW         = 1.f;     // viewport size, pixels
        float  vpH         = 1.f;
        double proj[16]    = { 0 };   // composite world→normalised-device matrix
        bool   projValid   = false;   // false → skip viewport clipping of the footprint
        double frustum[24] = { 0 };   // 6 world-space frustum planes
    };

    // One node of the LOD cut, with the two numbers the budget stage needs.
    // No point payload is ever touched to produce these: `need` comes from the
    // node's AABB and the camera, `avail` is NodeDesc::pointCount.
    struct CutNode {
        int      idx;
        float    need;    // points required to cover its screen footprint
        float    dist;    // camera → closest point of the node's bbox, world units
        uint32_t avail;   // points the node actually stores
    };

    // How many points of a node to actually draw this frame. This is the whole
    // output of the budget evaluation, and the only thing rebuildCloud() needs.
    struct NodeTake {
        int      idx;
        uint32_t take;
        float    dist = 0.f;   // camera → node bbox, carried over from the cut:
                               // orders the load queue (nearest first)
    };

    // Diagnostic-only: counts of WHY each branch stopped refining, so a stall
    // can be told apart from "coverage already satisfied" vs "hit a leaf" vs
    // "hit the node cap" without guessing. Only populated when OOC_LOD_DEBUG=1.
    struct SelectStats {
        int  stopLeaf     = 0;  // branch stopped: no children (bottom of tree)
        int  stopCoverage = 0;  // branch stopped: this level already matches the need
        int  stopNoKids   = 0;  // branch stopped: no child intersects the frustum
        bool stopAvailCap = false;  // whole loop stopped: cut holds enough points already
        bool stopNodeCap  = false;  // whole loop stopped: cut-size guard rail
        int  minLevel = 0, maxLevel = 0;  // octree level range of the final cut
    };

    // Summary of the budget evaluation, for the debug log and the status bar.
    struct BudgetStats {
        int64_t desired  = 0;    // Σ min(need, avail) over the cut
        int64_t granted  = 0;    // Σ take
        double  overshoot = 0.0; // desired / budget  (>1 → thinning happened)
        double  lambda   = 0.0;  // water-filling level (0 when no thinning)
        // Fraction of what it asked for that the NEAREST and the FARTHEST node
        // of the cut actually got. This is the near/far weighting made visible:
        // under thinning the near one should stay well above the far one.
        double  nearFrac = 1.0;
        double  farFrac  = 1.0;
    };

    // Builds the octree cut for the current camera, WITHOUT consulting the
    // budget and without reading a single point: starting from the root, a node
    // is replaced by its in-frustum children only while the children's stored
    // point count approximates the on-screen need better than the node's own
    // does. Far-away subtrees therefore terminate at a high level all by
    // themselves, and nearby ones descend to the leaves.
    // Guarantees the cut always tiles the whole visible volume (no holes).
    // `availCap` bounds the points the cut may CONTAIN (not draw). A node is
    // read whole however little of it is drawn, so refining past the point
    // where the budget could never show the extra detail buys nothing and
    // costs I/O on every frame — which is what makes a drag stutter.
    void selectCut(const ViewInfo& vi, float spacingPx, int64_t availCap,
                   std::vector<CutNode>& cut, SelectStats* stats = nullptr);

    // Turns the cut into a per-node point count that fits `budget`.
    // Below budget nothing is thinned. Above it, every node is thinned by a
    // WEIGHTED max-min fair share whose weight favours nearby nodes, so the
    // overshoot is paid mostly by the distant parts of the view.
    static void assignTakes(const std::vector<CutNode>& cut, int64_t budget,
                            std::vector<NodeTake>& takes, BudgetStats& bs);

    float projectedDiamPx(const float* bmin, const float* bmax,
                          double cx, double cy, double cz,
                          double focalPx) const;

    // On-screen area of the node, in px², clipped to the viewport: a node half
    // out of frame must not claim budget for the half nobody sees.
    // distOut receives the camera→centre distance computed on the way.
    float projectedScreenAreaPx(const NodeDesc& n, const ViewInfo& vi,
                                float& distOut) const;

    static bool inFrustum(const float* bmin, const float* bmax,
                          const double planes[24]);

    // Merge the given nodes into a single vtkPolyData and upload, drawing at
    // most `take` points of each (uniformly strided over the node's visible
    // points). Returns the number of points actually uploaded (mask-aware),
    // which is what visiblePoints() reports.
    size_t rebuildCloud(const std::vector<NodeTake>& takes);

    // Rebuild the octree wireframe overlay for the node set actually rendered.
    void rebuildBoxes(const std::vector<NodeTake>& rendered,
                      const double frustumPlanes[24]);
    void clearBoxes();                 // empty overlay + zeroed stats
    void ensureSubtreeTotals();        // lazily fill subtreeTotal_ (O(N log N))

    // Synchronously load octree levels 0..maxLevel into cache so the first
    // updateScene() can show full coarse coverage with no holes.
    void preloadTopLevels(int maxLevel);

    void enqueueLoad(int nodeIdx);

    // Issues the read-ahead hints for the nodes enqueueLoad() has queued since
    // the last call, from the node-load pool (see the definition for why not
    // from the caller).
    void startPrefetch();
    std::vector<int> pendingPrefetch_;

    // Fits the camera's clipping range to the whole cloud (far) and to the
    // focal distance (near). Runs on EVERY camera event, including the ones
    // whose LOD re-evaluation is throttled away — see updateScene().
    void updateClippingRange();

    // Interact-mode (drag) budget derived from the still-mode one: kept much
    // lower so dragging stays smooth even if the user raises the still budget.
    static int64_t interactBudgetFor(int64_t stillBudget);

private slots:
    void onNodeReady(int nodeIdx, std::shared_ptr<std::vector<Point3f>> data);
    void onBatchTimeout();   // coalesced rebuild + render after node loads

private:
    ICloudSource*    cloud_;
    vtkRenderer* renderer_;

    // See setModelMatrix(): scene = R·local + t.
    bool   hasModel_ = false;
    double modelR_[3][3] = { {1, 0, 0}, {0, 1, 0}, {0, 0, 1} };
    double modelT_[3]    = { 0, 0, 0 };
    double model16_[16]  = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
    double sceneBounds_[6] = { 1, -1, 1, -1, 1, -1 };
    void   cloudSceneBounds(double out[6]) const;   // the cloud's AABB in the scene frame

    float      targetSpacingPx_ = 2.0f;   // see setTargetSpacingPx()
    bool       interacting_ = false;
    int64_t    stillBudget_    = suggestStillBudget();
    int64_t    interactBudget_ = interactBudgetFor(stillBudget_);
    ColorMode  colorMode_   = ColorMode::Rgb;
    DensityMap* densityMap_ = nullptr;
    PointMask*  pointMask_  = nullptr;
    std::shared_ptr<const ColorOverlay> overlay_;   // see setColorOverlay()

    // ── Per-source state ─────────────────────────────────────────────────────
    SourceMask::Bits srcVisible_{ ~0ull, ~0ull, ~0ull, ~0ull };
    bool             srcFiltering_ = false;     // some source is off
    bool             paletteAlways_ = false;    // see setSourcePaletteAlways()
    std::array<std::array<uint8_t, 3>, 256> srcPalette_{};

    // A node's points are grouped by source (the importer writes them run by
    // run), so "which points belong to which source" is a handful of runs.
    // Found once per node by scanning Point3f::pad, then kept: node payloads
    // never change. Indexed by node; null = not scanned yet.
    struct SrcRun { uint32_t first, end; uint8_t src; };
    using SrcRuns = std::vector<SrcRun>;
    std::vector<std::shared_ptr<const SrcRuns>> srcRuns_;
    std::shared_ptr<const SrcRuns> sourceRunsOf(int nodeIdx, const Point3f* pts, uint32_t n);

    // ── Attribute colouring state ─────────────────────────────────────────────
    //   attrCloud_ is resolved once at construction (dynamic_cast of cloud_):
    //   a LodManager is rebuilt from scratch on every file switch (see
    //   MainWindow::openCloud), so it can never go stale mid-lifetime. nullptr
    //   for any non-OocCloud backend (COPC, Potree) — those carry no attribute
    //   stream, and Attribute mode degrades to Rgb for them.
    OocCloud* attrCloud_          = nullptr;
    AttrField attrField_          = AttrField::Intensity;
    std::vector<float>   attrScratch_;       // scratch: continuous-field values, this frame
    std::vector<uint8_t> attrHasScratch_;    // parallel to attrScratch_: 0 where a label
                                             // already coloured that output slot. Bytes, not
                                             // vector<bool>: the fill threads write
                                             // neighbouring slots concurrently.

    // ── Resolved-node bookkeeping ────────────────────────────────────────────
    //   Two regimes, chosen once at construction from cloud_->isMapped():
    //
    //   zero-copy (OOC1/COPC/Potree2 with a live mmap)
    //       nodeState_ alone. A node is "loaded" once its pages have been faulted
    //       in by the background task; the points themselves are read straight
    //       out of the mapping via nodeDataView(), so cache_ stays empty.
    //       This is what keeps the viewer's own footprint flat: the payload
    //       lives only in the OS page cache, which the kernel can reclaim under
    //       pressure — a second copy in cache_ could not be reclaimed at all.
    //
    //   fallback (no mmap: Potree1, or a mapping that failed)
    //       nodeState_ + cache_, as before: the payload is materialised into an
    //       owned vector because there is nothing stable to point at.
    //
    //   Everything above this pair goes through nodePoints(), so no caller
    //   needs to know which regime is active.
    //
    //   nodeState_ is one byte per node, indexed by node: it is consulted for
    //   every node of the cut on every frame (and for every ancestor walked
    //   while a tile is still loading), which a hash set made measurably
    //   slower than the arithmetic around it.
    enum : uint8_t { kUnresolved = 0, kLoading = 1, kReady = 2 };
    std::vector<uint8_t> nodeState_;
    int                  loadingCount_ = 0;   // nodes currently kLoading
    bool isReady(int nodeIdx) const { return nodeState_[static_cast<size_t>(nodeIdx)] == kReady; }
    std::unordered_map<int, std::shared_ptr<std::vector<Point3f>>> cache_;

    // cloud_->isMapped() sampled once: a backend cannot gain or lose its
    // mapping mid-session, and this is read on every node access.
    bool zeroCopy_ = false;

    // Points of a resolved node: the mmap view when available, else the cached
    // vector. nullptr / count 0 when the node is not resolved yet, or resolved
    // but genuinely empty (this octree has such nodes).
    // The returned pointer is valid until the next updateScene() at the latest;
    // callers must not retain it across frames.
    const Point3f* nodePoints(int nodeIdx, uint32_t& countOut) const;

    // True when the node is resolved AND has at least one point to draw — the
    // test the ancestor-placeholder walk needs.
    bool nodeHasPoints(int nodeIdx) const;

    // Time since the last LOD re-evaluation, used to throttle them during a
    // drag (see updateScene). Invalid = "no drag frame evaluated yet".
    QElapsedTimer interactClock_;

    // Coalesces rapid onNodeReady() calls into a single rebuild+render per batch.
    // The interval adapts to what a refresh costs (see onBatchTimeout): with a
    // large still budget one rebuild + render can take longer than the 16 ms
    // floor, and refreshing back to back would leave the UI thread no time for
    // input while a view is still streaming in.
    QTimer* batchTimer_ = nullptr;
    int     batchIntervalMs_ = 16;
    QElapsedTimer batchClock_;       // time since the last batch refresh

    // Dedicated pool for enqueueLoad()'s node-load tasks, sized by
    // ICloudSource::ioThreadCount() (well above the physical core count: the
    // work is page-fault-wait bound, not CPU-bound — see that function's
    // comment). Kept separate from QThreadPool::globalInstance(), which
    // every OTHER background task in this codebase (density/noise
    // estimation, RANSAC, KNN search, KPConv inference — genuinely CPU-bound
    // work) still uses at its OS-sized default; sharing one oversubscribed
    // pool between the two would starve compute-bound tasks of cores for no
    // benefit to page-fault-bound ones.
    QThreadPool nodeLoadPool_;

    // Helpers for rebuildCloud()'s fill pass (CPU-bound, short-lived bursts on
    // behalf of the UI thread, which works alongside them). Private so that a
    // long selection or classification job occupying the global pool cannot
    // delay a frame.
    QThreadPool fillPool_;

    // ── Geometry buffers ─────────────────────────────────────────────────────
    //   Owned here, kept across rebuilds and only ever grown; the VTK arrays of
    //   each frame merely wrap them (vtk…Array::SetArray with save = 1). A still
    //   frame at a 20 M-point budget is ~380 MB of coordinates, colours and
    //   point ids: allocating that afresh on every rebuild meant mapping and
    //   page-faulting all of it again each time, and briefly holding two
    //   generations at once.
    //
    //   Deliberately uninitialised storage (no vector: growing one would zero
    //   the new part and copy the old, both wasted — every rebuild rewrites
    //   everything it hands to VTK).
    //
    //   Declared BEFORE mapper_: the mapper's current polydata points into
    //   these, so they must be destroyed after it.
    template <class T> struct GrowBuffer {
        std::unique_ptr<T[]> data;
        size_t               capacity = 0;
        // Storage for at least n elements; contents are lost when it grows
        // (returns true in that case).
        bool ensure(size_t n) {
            if (n <= capacity) return false;
            const size_t want = n + n / 8;       // headroom: takes creep as tiles load
            data.reset();                        // free first: never two generations
            data.reset(new T[want]);
            capacity = want;
            return true;
        }
    };
    GrowBuffer<float>         coordBuf_;   // xyz per drawn point
    GrowBuffer<unsigned char> colBuf_;     // rgb per drawn point
    // The single poly-vertex cell's connectivity: always 0,1,2,… so any prefix
    // of it is valid and it is only (re)written when the buffer grows.
    GrowBuffer<int32_t>       connBuf_;
    size_t                    connFilled_ = 0;

    // Single actor for the entire visible cloud
    vtkSmartPointer<vtkActor>          actor_;
    vtkSmartPointer<vtkPolyDataMapper> mapper_;
    bool actorInScene_ = false;

    // Scratch for updateScene()'s ancestor fallback: take accumulated per node
    // (indexed by node, all zero between frames) and the nodes it touched.
    std::vector<uint32_t> takeScratch_;
    std::vector<int>      takeTouched_;

    // Last rendered (node, quantised take) pairs, sorted, for change detection.
    // The take is part of the signature because it now varies continuously with
    // camera distance: two frames with the same node set can still owe very
    // different point counts. It is quantised (see kTakeQuantSteps) so that
    // imperceptible density changes during a drag do not pay for a rebuild.
    std::vector<std::pair<int, uint32_t>> lastSignature_;

    int visibleCount_  = 0;
    int visiblePoints_ = 0;

    // ── Octree box overlay ───────────────────────────────────────────────────
    bool                               showBoxes_    = false;
    bool                               boxesInScene_ = false;
    vtkSmartPointer<vtkActor>          boxActor_;
    vtkSmartPointer<vtkPolyDataMapper> boxMapper_;
    BoxStats                           boxStats_;

    // Total points stored in each node's whole subtree (node included).
    // Denominator of the "displayed / available" ratio. Built on first use.
    std::vector<int64_t> subtreeTotal_;

    // Scratch buffer reused across frames: points currently rendered inside
    // each node's volume (the node's own contribution plus its descendants').
    std::vector<int64_t> shownScratch_;
};
