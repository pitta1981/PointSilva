#pragma once
#include "OocCloud.h"      // still needed: the import path builds .ooc files
#include "ICloudSource.h"  // the viewer itself is backend-agnostic
#include "LassoSelector.h"
#include "PlaneSelector.h"
#include "NeighborSearch.h"
#include "DensityMap.h"
#include "PointMask.h"
#include "NoiseFilter.h"
#include "TressDetector.h"
#include "AttrColoring.h"
#include "SourceState.h"
#ifdef HAVE_ONNXRUNTIME
#include "KPConvClassifier.h"
#endif
#include <QMainWindow>
#include <QElapsedTimer>
#include <QPoint>
#include <QPointF>
#include <memory>
#include <vector>
#include <vtkSmartPointer.h>
#include <vtkRenderer.h>
#include <vtkActor.h>
#include <vtkPolyDataMapper.h>

class QVTKOpenGLNativeWidget;
class QLabel;
class QSlider;
class QPushButton;
class QDoubleSpinBox;
class QSpinBox;
class QTimer;
class QMenu;
class QAction;
class QActionGroup;
class QDockWidget;
class QTreeWidget;
class QTreeWidgetItem;
class SourceCombo;
class ViewGizmo;

class LodManager;
class LassoOverlay;
class PointCloudInteractorStyle;
class vtkGenericOpenGLRenderWindow;

// ── MainWindow ────────────────────────────────────────────────────────────────
//   Integrates:
//     • QVTKOpenGLNativeWidget for rendering
//     • LodManager for out-of-core LOD display
//     • LassoSelector for full-cloud polygon selection (out-of-core)
//     • PointCloudInteractorStyle for trackball + lasso capture
//
//   Launch: MainWindow win("path/to/cloud.ooc");  win.show();
// Several .las/.e57 files → one multi-source .ooc, through the same dialogs
// the GUI uses (output path, import options, progress). Returns the .ooc
// path, or empty when cancelled or failed (the user has been told why).
// Usable before any window exists (startup dialog in main.cpp).
QString mergeCloudsWithDialogs(QWidget* parent, const QStringList& files);
QString chooseImportDestination(QWidget* parent, const QString& source);
bool checkNewCloudSidecars(QWidget* parent, const QString& destination);

class MainWindow : public QMainWindow
{
    Q_OBJECT
public:
    explicit MainWindow(const QString& oocPath, QWidget* parent = nullptr);
    ~MainWindow() override;

protected:
    bool eventFilter(QObject* obj, QEvent* ev) override;   // keeps overlay sized

private slots:
    void onCameraInteracting();
    void onCameraStill();
    // Undo trail for accidental mouse gestures (rotate/pan/zoom).
    void onCameraInteractionStart();   // pushes the pre-gesture camera state
    void onPreviousViewClicked();      // pops it and restores the camera
    void onSpacingChanged(int sliderVal);
    void onMaxPointsChanged(int thousandsOfPoints);
    void onLassoToggled(bool on);
    void onLassoDrawn(const std::vector<QPoint>& qtPts, Qt::KeyboardModifiers mods);
    void onSelectionComplete(SelectionResult result);
    void onPlaneToggled(bool on);
    void onPlaneSelectionComplete(SelectionResult result);
    void clearHighlight();
    void onOpenFile();
    void onMergeFiles();           // several LAS/E57 → one multi-source .ooc (Rust importer)
    void onAppendData();           // add registered LAS/E57/OOC data to the open .ooc
    void onOptimizeFile();         // check for / remove obsolete data in the open .ooc
    void onImportAlign();          // import unregistered data, align it (pairs + G-ICP), add it
    void onShowStorageMetrics();   // backend efficiency panel (OOC1 vs COPC)
    void onExportCloud();          // write the cloud back out as LAS/LAZ/E57
    void onExportSources();        // chosen sources to LAS/LAZ/E57, aligned or original coordinates
    void onDensityToggled(bool on);
    void onOctreeBoxesToggled(bool on);   // octree AABB overlay
    void onColorByTriggered(QAction* act);   // "View → Color by" menu selection
    // ── Mask actions ──────────────────────────────────────────────────────────
    void onHideSelection();      // hide lastSelection_ points
    void onLabelSelection();     // assign a name+colour label to lastSelection_
    void onUnhideAll();          // clear entire PointMask
    // ── Noise filter ──────────────────────────────────────────────────────────
    void onNoiseClicked();
    void onNoiseDetectionComplete(SelectionResult result);
    // ── Tress (braid) detector ─────────────────────────────────────────────────
    void onTressToggled(bool on);
    void onTressParamsClicked();   // open the threshold dialog
    void onTressDetectionComplete(SelectionResult result, TressStats stats);
    // ── Neighbor search (K-nearest / radius, full out-of-core cloud) ───────────
    void onKnnToggled(bool on);
    void onRadiusToggled(bool on);
    void onNeighborQueryComplete(NeighborResult result);
#ifdef HAVE_ONNXRUNTIME
    // ── KPConv AI classifier ──────────────────────────────────────────────────
    void onKPConvToggled(bool on);
    void onKPConvClassificationComplete(std::vector<SelectionResult> perClass);
    // Reflects the just-loaded model's kind in the toolbar: V2's input grid
    // is fixed by its own calibration, so the Δ spacing spinner (a free V1
    // parameter) is disabled and relabelled rather than silently ignored.
    void onKPConvModelLoaded();
#endif

private:
#ifdef HAVE_ONNXRUNTIME
    // ── KPConv results panel ──────────────────────────────────────────────────
    //   Every classification run is kept; the dock lists runs → classes with
    //   checkboxes, and the overlay draws every checked (run, class) pair in
    //   its class colour.
    void setupKPConvPanel();
    void addKPConvTreeItem(int runIndex);
    void refreshKPConvOverlay();
    void onKPConvItemChanged(QTreeWidgetItem* item, int column);
    void onKPConvTreeContextMenu(const QPoint& pos);
    void setAllKPConvChecks(bool on, int onlyClass = -1);
    void useCheckedKPConvAsSelection();
    void clearKPConvRuns();
#endif

private:
    void setupVtk(const QString& oocPath);
    void setupToolbar();
    void setupMenuBar();
    void updateStatus(const QString& extra = {});
    // hr/hg/hb: highlight colour (yellow by default, orange for noise)
    void highlightSelection(const SelectionResult& result,
                            uint8_t hr = 255, uint8_t hg = 220, uint8_t hb = 0);
    // mods: Qt::ShiftModifier → add to selection, Qt::ControlModifier → subtract.
    void onPlanePick(QPointF pos, Qt::KeyboardModifiers mods);
    // Resolves the click to a 3-D point, then hunts for braids around it.
    void onTressPick(QPointF pos);
    // isKnn: true → findKNearest with knnKSpin_ value, false → findInRadius with radiusSpin_ value.
    void onNeighborPick(QPointF pos, bool isKnn);
    // Draws result.points directly (already resolved by the query itself, so
    // this does NOT depend on which nodes LodManager currently has cached).
    void highlightNeighbors(const NeighborResult& result);
    void setHighlightInteractive(bool interacting);
    void removeSelectionActor();
    static void mergeSelection(SelectionResult& base, const SelectionResult& add);
    static void subtractSelection(SelectionResult& base, const SelectionResult& sub);
    void saveMask();   // write sidecar and force LodManager rebuild
    bool prepareMergeMasks(const QStringList& files);

    // Load a new .ooc cloud, reinitialise all subsystems, reset camera.
    // Calling this while the previous cloud is open is safe.
    void openCloud(const QString& oocPath);
    void fitCamera();

    // ── View gizmo (bottom-left): rotate by plane, move by axis ───────────────
    //   The gizmo only reports mouse movement; these move the camera the same
    //   way a trackball drag does (one undo step per gesture, interactive LOD
    //   while moving, full quality on release).
    void syncViewGizmo();                       // redraw it from the camera
    void rotateViewAbout(int axis, double radians);   // scene turns about world axis
    void moveViewAlong(int axis, double pixels);      // scene slides along world axis
    void lookAlongAxis(int axis);                     // camera on +axis, looking at the focal point
    void placeViewGizmo();
    ViewGizmo*      viewGizmo_         = nullptr;
    unsigned long   cameraObserverTag_ = 0;

    // Snapshot of the active camera, enough to restore rotate/pan/zoom
    // (no parallel projection anywhere in this app, so no ParallelScale).
    struct CameraState {
        double pos[3];
        double focal[3];
        double viewUp[3];
    };

    // Enables/shows exactly the "Color by" attribute entries the just-loaded
    // cloud_ actually carries, and resets the menu's checked state to match
    // the freshly constructed LodManager (which always starts at Rgb).
    // Called once from the constructor and once from openCloud() — both
    // places that (re)create lodMgr_ for a new cloud_.
    void refreshColorByMenu();

    // ── VTK objects ──────────────────────────────────────────────────────────
    QVTKOpenGLNativeWidget*                       vtkWidget_  = nullptr;
    LassoOverlay*                                 lassoOverlay_ = nullptr;
    vtkSmartPointer<vtkGenericOpenGLRenderWindow> renderWin_;
    vtkSmartPointer<vtkRenderer>                  renderer_;
    vtkSmartPointer<PointCloudInteractorStyle>    style_;
    vtkSmartPointer<vtkActor>                     selActor_;   // yellow highlight
    // The highlight's geometry at the still budget, and (only when the
    // selection is larger than the interactive budget) a thinned copy shown
    // while the camera moves — see setHighlightInteractive().
    vtkSmartPointer<vtkPolyDataMapper>            selMapperFull_;
    vtkSmartPointer<vtkPolyDataMapper>            selMapperLite_;
    vtkSmartPointer<vtkActor>                     neighborActor_;   // K-NN/radius result highlight

    // ── Logic ────────────────────────────────────────────────────────────────
    // Held as the interface, not as a concrete backend: whether these points
    // came from an .ooc octree or straight out of a COPC/LAZ file is decided
    // once, by openCloudSource(), and nothing downstream needs to know.
    std::unique_ptr<ICloudSource>   cloud_;
    std::unique_ptr<LodManager>     lodMgr_;
    std::unique_ptr<LassoSelector>  lassoSel_;
    std::unique_ptr<PlaneSelector>  planeSel_;
    std::unique_ptr<DensityMap>     densityMap_;
    std::unique_ptr<PointMask>      pointMask_;
    std::unique_ptr<NoiseFilter>    noiseFilter_;
    std::unique_ptr<TressDetector>  tressDetector_;
    std::unique_ptr<NeighborSearch> neighborSearch_;
#ifdef HAVE_ONNXRUNTIME
    std::unique_ptr<KPConvClassifier> kpconvClassifier_;
    // One entry per completed classification click.
    struct KPConvRun {
        int   id;
        float cx, cy, cz;
        float radius, spacing, tileRadius;
        std::vector<SelectionResult> perClass;   // index = class
    };
    std::vector<KPConvRun>            kpconvRuns_;
    int                               kpconvNextRunId_ = 1;
    KPConvRun                         kpconvPending_{};   // params of the run in flight
    QDockWidget*                      kpconvDock_  = nullptr;
    QTreeWidget*                      kpconvTree_  = nullptr;
    bool                              kpconvTreeUpdating_ = false;   // mute itemChanged
    bool                              kpconvOverlayQueued_ = false;  // rebuild already scheduled
#endif
    SelectionResult                 lastSelection_;   // accumulated plane/lasso/noise selection
    // SelectionMode: New=replace current selection, Add=union, Subtract=set-difference.
    // The persistent mode is controlled by modeAddBtn_/modeSubBtn_; Shift/Alt override it.
    enum class SelectionMode { New, Add, Subtract };
    SelectionMode                   pendingLassoMode_ = SelectionMode::New;
    SelectionMode                   pendingPlaneMode_ = SelectionMode::New;
    QString cloudPath_;

    // ── UI ───────────────────────────────────────────────────────────────────
    QLabel*          statusLabel_     = nullptr;
    QPushButton*     lassoBtn_        = nullptr;
    QPushButton*     planeBtn_        = nullptr;
    QDoubleSpinBox*  toleranceSpin_   = nullptr;   // plane thickness
    QDoubleSpinBox*  connectSpin_     = nullptr;   // adjacency gap for BFS
    bool             planePicking_    = false;
    QPushButton*     densityBtn_      = nullptr;
    QWidget*         densityScale_    = nullptr;
    QPushButton*     octreeBoxBtn_    = nullptr;   // octree AABB overlay toggle
    // ── "View → Color by" menu ────────────────────────────────────────────────
    //   One exclusive, checkable action per mode. RGB/Elevation/Density are
    //   fixed entries; the attribute entries mirror kAllAttrFields and are
    //   individually shown/enabled per file by refreshColorByMenu() — a COPC
    //   or v1/v2 .ooc has none of them to offer.
    QMenu*           colorByMenu_        = nullptr;
    QActionGroup*    colorByGroup_       = nullptr;
    QAction*         colorByRgbAct_      = nullptr;
    QAction*         colorByDensityAct_  = nullptr;   // kept in sync with densityBtn_
    struct ColorByAttrAction { QAction* action; AttrField field; };
    std::vector<ColorByAttrAction> colorByAttrActs_;
    // ── Merged sources (multi-source files only) ──────────────────────────────
    //   One entry per scan: colour, visibility, lock. The combo in the toolbar
    //   edits it; everything else only reads it:
    //     colour      → LodManager's "Source file" colour mode
    //     visibility  → LodManager skips the source, and no selection tool
    //                   keeps its points (restrictToVisible)
    //     lock        → hide / label / clear leave its points alone (skipLocked)
    //   Persisted next to the cloud, in <cloud>.ooc1sources.
    SourceState*     sourceState_        = nullptr;
    SourceCombo*     sourceCombo_        = nullptr;
    QAction*         sourceComboAct_     = nullptr;   // toolbar slot of the combo
    void             refreshSourcePanel();            // (re)build for the loaded cloud_
    // Drops from `sel` the points of sources that are switched off; returns how many.
    uint64_t         restrictToVisible(SelectionResult& sel);
    // Drops from `sel` the points of locked sources; returns how many.
    uint64_t         skipLocked(SelectionResult& sel);
    // ── Mask action buttons ───────────────────────────────────────────────────
    QPushButton*     hideBtn_         = nullptr;   // hide lastSelection_
    QPushButton*     labelBtn_        = nullptr;   // label lastSelection_
    QPushButton*     unhideAllBtn_    = nullptr;   // clear entire mask
    QPushButton*     noiseBtn_        = nullptr;   // launch NoiseFilter
    QPushButton*     tressBtn_        = nullptr;   // launch TressDetector (pick mode)
    QDoubleSpinBox*  tressRadiusSpin_ = nullptr;   // query sphere around the click
    QPushButton*     tressParamsBtn_  = nullptr;   // open the threshold dialog
    bool             tressPicking_    = false;
    // Thresholds survive across picks so tuning is iterative: run, read the
    // rejection tally in the status bar, adjust, run again.
    TressDetector::Params tressParams_;
    TressStats            lastTressStats_;
    // ── Neighbor search (K-nearest / radius) ────────────────────────────────────
    QPushButton*     knnBtn_          = nullptr;
    QSpinBox*        knnKSpin_        = nullptr;   // K value
    QPushButton*     radiusBtn_       = nullptr;
    QDoubleSpinBox*  radiusSpin_      = nullptr;   // search radius
    bool             knnPicking_      = false;
    bool             radiusPicking_   = false;
#ifdef HAVE_ONNXRUNTIME
    QPushButton*     kpconvBtn_       = nullptr;   // AI classify (KPConv)
    QDoubleSpinBox*  kpconvRadiusSpin_ = nullptr;  // query sphere around the click
    QDoubleSpinBox*  kpconvSpacingSpin_ = nullptr; // voxel spacing of the model input
    QDoubleSpinBox*  kpconvTileSpin_  = nullptr;   // radius of each inference tile
    QPushButton*     kpconvPanelBtn_  = nullptr;   // show/hide the results dock
    bool             kpconvPicking_   = false;     // waiting for a pick click
#endif
    // ── Selection mode toggle ─────────────────────────────────────────────────
    QPushButton*     modeAddBtn_      = nullptr;   // persistent Add mode
    QPushButton*     modeSubBtn_      = nullptr;   // persistent Subtract mode
    QTimer*  stillTimer_    = nullptr;
    float    curSpacingPx_  = 2.0f;   // target on-screen point spacing (LOD detail slider)
    QSpinBox* maxPtsSpin_ = nullptr;   // still-view point budget, in thousands of points

    // ── Camera undo ("Previous view") ─────────────────────────────────────────
    //   One entry pushed per mouse-driven camera gesture (see
    //   onCameraInteractionStart()), capped in the .cpp; lets an accidental
    //   rotate/pan/zoom be undone.
    QPushButton*            prevViewBtn_ = nullptr;
    std::vector<CameraState> viewHistory_;
    QElapsedTimer            wheelClock_;   // time since the last wheel tick

    // Returns the effective selection mode: Shift/Alt override the persistent button state.
    SelectionMode currentMode(Qt::KeyboardModifiers mods) const;
};
