#pragma once
#include "OocCloud.h"
#include "LassoSelector.h"
#include "PlaneSelector.h"
#include "NeighborSearch.h"
#include "DensityMap.h"
#include "PointMask.h"
#include "NoiseFilter.h"
#include "TressDetector.h"
#ifdef HAVE_ONNXRUNTIME
#include "KPConvClassifier.h"
#endif
#include <QMainWindow>
#include <QPoint>
#include <QPointF>
#include <memory>
#include <vector>
#include <vtkSmartPointer.h>
#include <vtkRenderer.h>
#include <vtkActor.h>

class QVTKOpenGLNativeWidget;
class QLabel;
class QSlider;
class QPushButton;
class QDoubleSpinBox;
class QSpinBox;
class QTimer;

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
    void onSSEChanged(int sliderVal);
    void onMaxPointsChanged(int thousandsOfPoints);
    void onLassoToggled(bool on);
    void onLassoDrawn(const std::vector<QPoint>& qtPts, Qt::KeyboardModifiers mods);
    void onSelectionComplete(SelectionResult result);
    void onPlaneToggled(bool on);
    void onPlaneSelectionComplete(SelectionResult result);
    void clearHighlight();
    void onOpenFile();
    void onDensityToggled(bool on);
    void onOctreeBoxesToggled(bool on);   // octree AABB overlay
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
    static void mergeSelection(SelectionResult& base, const SelectionResult& add);
    static void subtractSelection(SelectionResult& base, const SelectionResult& sub);
    void saveMask();   // write sidecar and force LodManager rebuild

    // Load a new .ooc cloud, reinitialise all subsystems, reset camera.
    // Calling this while the previous cloud is open is safe.
    void openCloud(const QString& oocPath);
    void fitCamera();

    // ── VTK objects ──────────────────────────────────────────────────────────
    QVTKOpenGLNativeWidget*                       vtkWidget_  = nullptr;
    LassoOverlay*                                 lassoOverlay_ = nullptr;
    vtkSmartPointer<vtkGenericOpenGLRenderWindow> renderWin_;
    vtkSmartPointer<vtkRenderer>                  renderer_;
    vtkSmartPointer<PointCloudInteractorStyle>    style_;
    vtkSmartPointer<vtkActor>                     selActor_;   // yellow highlight
    vtkSmartPointer<vtkActor>                     neighborActor_;   // K-NN/radius result highlight

    // ── Logic ────────────────────────────────────────────────────────────────
    std::unique_ptr<OocCloud>       cloud_;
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
    std::vector<SelectionResult>      kpconvPerClass_;   // last classification result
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
    bool             kpconvPicking_   = false;     // waiting for a pick click
#endif
    // ── Selection mode toggle ─────────────────────────────────────────────────
    QPushButton*     modeAddBtn_      = nullptr;   // persistent Add mode
    QPushButton*     modeSubBtn_      = nullptr;   // persistent Subtract mode
    QTimer*  stillTimer_  = nullptr;
    float    curSSE_      = 2.0f;
    QSpinBox* maxPtsSpin_ = nullptr;   // still-view point budget, in thousands of points

    // Returns the effective selection mode: Shift/Alt override the persistent button state.
    SelectionMode currentMode(Qt::KeyboardModifiers mods) const;
};
