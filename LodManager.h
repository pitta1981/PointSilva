#pragma once
#include "OocCloud.h"
#include "DensityMap.h"
#include "PointMask.h"
#include <QObject>
#include <QTimer>
#include <unordered_map>
#include <unordered_set>
#include <memory>
#include <vector>
#include <vtkSmartPointer.h>
#include <vtkActor.h>
#include <vtkPolyDataMapper.h>

class vtkRenderer;

// ── LodManager ───────────────────────────────────────────────────────────────
//   Renders the visible octree nodes as a SINGLE actor (one draw call).
//   All cached visible nodes are merged into one vtkPolyData per frame;
//   the merge only happens when the visible set actually changes.
//
//   Two LOD modes:
//     • Still   : full SSE threshold, max stillBudget() points (configurable,
//       defaults to a value derived from available system RAM).
//     • Interact: SSE × kInteractSseMul, max interactBudget() points (scales
//       down from the still budget).
//       Call setInteracting(true) on drag start, setInteracting(false) on release.
class LodManager : public QObject
{
    Q_OBJECT
public:
    LodManager(OocCloud* cloud, vtkRenderer* renderer, QObject* parent = nullptr);
    ~LodManager() override;

    // Call whenever the camera changes (both during drag and after still).
    void updateScene();

    // Switch between drag LOD and full-quality LOD.
    void setInteracting(bool on) { interacting_ = on; }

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

    enum class ColorMode { Rgb, Density };
    void setColorMode(ColorMode m, DensityMap* dm = nullptr);

    // Set the point-flag overlay.  Pass nullptr to disable masking.
    // Call maskChanged() after any PointMask modification to force a rebuild.
    void setPointMask(PointMask* mask);
    void maskChanged();

    void  setSSEpx(float px) { baseSse_ = px; }
    float ssePixels()   const { return baseSse_; }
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

    // Point data for a cached node (nullptr if not yet loaded).
    // Used by MainWindow to build the lasso-selection highlight.
    // When the file is mmap'd the returned pointer is into mapped memory;
    // when not, it points into the fallback vector cache.
    const Point3f* getNodeData(int nodeIdx, uint32_t& countOut) const;

private:
    // Greedy screen-space-error node selection.
    // Starts from the root (whole model covered) and repeatedly refines the
    // node with the LARGEST projected on-screen size, replacing it with its
    // in-frustum children, as long as the total point count stays within
    // `budget`.  Guarantees: (a) the entire visible volume is always covered,
    // (b) the total never exceeds budget (so no downstream point-cap ever has
    // to truncate the set spatially), (c) detail is distributed by screen size
    // rather than by traversal order — no region is starved.
    void selectNodes(const double frustumPlanes[24],
                     double camX, double camY, double camZ,
                     double focalPx, float effSse, int64_t budget,
                     std::vector<int>& wanted);

    float projectedDiamPx(const float* bmin, const float* bmax,
                          double cx, double cy, double cz,
                          double focalPx) const;

    static bool inFrustum(const float* bmin, const float* bmax,
                          const double planes[24]);

    // Merge all nodes in `nodes` into a single vtkPolyData and upload.
    void rebuildCloud(const std::vector<int>& nodes);

    // Rebuild the octree wireframe overlay for the node set actually rendered.
    void rebuildBoxes(const std::vector<int>& rendered,
                      const double frustumPlanes[24]);
    void clearBoxes();                 // empty overlay + zeroed stats
    void ensureSubtreeTotals();        // lazily fill subtreeTotal_ (O(N log N))

    // Synchronously load octree levels 0..maxLevel into cache so the first
    // updateScene() can show full coarse coverage with no holes.
    void preloadTopLevels(int maxLevel);

    void enqueueLoad(int nodeIdx);

    // Interact-mode (drag) budget derived from the still-mode one: kept much
    // lower so dragging stays smooth even if the user raises the still budget.
    static int64_t interactBudgetFor(int64_t stillBudget);

private slots:
    void onNodeReady(int nodeIdx, std::shared_ptr<std::vector<Point3f>> data);
    void onBatchTimeout();   // coalesced rebuild + render after node loads

private:
    OocCloud*    cloud_;
    vtkRenderer* renderer_;

    float      baseSse_     = 2.0f;
    bool       interacting_ = false;
    int64_t    stillBudget_    = suggestStillBudget();
    int64_t    interactBudget_ = interactBudgetFor(stillBudget_);
    ColorMode  colorMode_   = ColorMode::Rgb;
    DensityMap* densityMap_ = nullptr;
    PointMask*  pointMask_  = nullptr;

    // When the file is mmap'd: just track which nodes have been prefetched
    // (their pages are in the OS page cache). rebuildCloud reads via nodeDataView.
    std::unordered_set<int> ready_;

    // Fallback cache used when mmap is not available, and always for getNodeData()
    // when the mmap pointer isn't stable long-term for the caller.
    std::unordered_map<int, std::shared_ptr<std::vector<Point3f>>> cache_;

    std::unordered_set<int> loading_;

    // Coalesces rapid onNodeReady() calls into a single rebuild+render per batch.
    QTimer* batchTimer_ = nullptr;

    // Single actor for the entire visible cloud
    vtkSmartPointer<vtkActor>          actor_;
    vtkSmartPointer<vtkPolyDataMapper> mapper_;
    bool actorInScene_ = false;

    // Last rendered node set (sorted) for change detection
    std::vector<int> lastRendered_;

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
