#include "MainWindow.h"
#include "LodManager.h"
#include "PlaneSelector.h"
#include "InteractorStyle.h"
#include "LassoOverlay.h"
#include <unordered_set>
#include <QPainter>
#include <QLinearGradient>

// ── Density colour-scale bar ──────────────────────────────────────────────────
//   Thin horizontal widget showing the blue→cyan→green→yellow→red gradient
//   with the actual min/max density values as overlay text.
class DensityScaleWidget : public QWidget {
public:
    explicit DensityScaleWidget(QWidget* parent = nullptr) : QWidget(parent) {
        setFixedSize(150, 20);
        setToolTip("Point density colour scale (log scale, pts per cubic unit)");
    }
    void setRange(float minD, float maxD) {
        minD_ = minD; maxD_ = maxD; update();
    }
protected:
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        QLinearGradient g(0, 0, width(), 0);
        g.setColorAt(0.00, QColor(  0,   0, 220));
        g.setColorAt(0.25, QColor(  0, 210, 210));
        g.setColorAt(0.50, QColor(  0, 200,   0));
        g.setColorAt(0.75, QColor(210, 210,   0));
        g.setColorAt(1.00, QColor(220,   0,   0));
        p.fillRect(rect(), g);
        p.setPen(Qt::white);
        QFont f = p.font(); f.setPointSize(7); p.setFont(f);
        QString lo = QString::number(double(minD_), 'g', 3);
        QString hi = QString::number(double(maxD_), 'g', 3);
        p.drawText(2, height() - 3, lo);
        int hiW = p.fontMetrics().horizontalAdvance(hi);
        p.drawText(width() - hiW - 2, height() - 3, hi);
    }
private:
    float minD_ = 0.f, maxD_ = 1.f;
};
#include <QVTKOpenGLNativeWidget.h>
#include <vtkGenericOpenGLRenderWindow.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkCamera.h>
#include <vtkCallbackCommand.h>
#include <vtkPoints.h>
#include <vtkCellArray.h>
#include <vtkPolyData.h>
#include <vtkUnsignedCharArray.h>
#include <vtkPointData.h>
#include <vtkPolyDataMapper.h>
#include <vtkActor.h>
#include <vtkProperty.h>
#include <vtkPointPicker.h>
#include <vtkNew.h>
#include "LodManager.h"
#include <QToolBar>
#include <QLabel>
#include <QSlider>
#include <QDoubleSpinBox>
#include <QPushButton>
#include <QTimer>
#include <QStatusBar>
#include <QVBoxLayout>
#include <QWidget>
#include <QFileInfo>
#include <QEvent>
#include <QMouseEvent>
#include <QInputDialog>
#include <QColorDialog>
#include <cmath>
#include <cstring>


// ── Constructor ───────────────────────────────────────────────────────────────

MainWindow::MainWindow(const QString& oocPath, QWidget* parent)
    : QMainWindow(parent)
{
    setWindowTitle("OOC Viewer  —  " + QFileInfo(oocPath).fileName());
    setupVtk(oocPath);
    setupToolbar();
    setupMenuBar();

    // Debounce timer: when the camera stops moving, do a full-quality update.
    stillTimer_ = new QTimer(this);
    stillTimer_->setSingleShot(true);
    stillTimer_->setInterval(120);   // ms
    connect(stillTimer_, &QTimer::timeout, this, &MainWindow::onCameraStill);

    // Initial render
    fitCamera();
    lodMgr_->updateScene();
    renderWin_->Render();
    updateStatus();
}

MainWindow::~MainWindow() = default;

// ── VTK setup ─────────────────────────────────────────────────────────────────

void MainWindow::setupVtk(const QString& oocPath)
{
    // ── Widget + render window ───────────────────────────────────────────────
    vtkWidget_ = new QVTKOpenGLNativeWidget(this);
    setCentralWidget(vtkWidget_);

    renderWin_ = vtkSmartPointer<vtkGenericOpenGLRenderWindow>::New();
    vtkWidget_->setRenderWindow(renderWin_);

    renderer_ = vtkSmartPointer<vtkRenderer>::New();
    renderer_->SetBackground(0.12, 0.12, 0.14);
    renderWin_->AddRenderer(renderer_);

    // ── Custom interactor style (trackball) ──────────────────────────────────
    //   Lasso drawing is handled by the Qt overlay below, not by VTK events.
    style_ = vtkSmartPointer<PointCloudInteractorStyle>::New();

    auto* iren = vtkWidget_->interactor();
    iren->SetInteractorStyle(style_);

    // ── Lasso overlay (Qt) — sits on top of the VTK widget ───────────────────
    lassoOverlay_ = new LassoOverlay(vtkWidget_);
    lassoOverlay_->setGeometry(vtkWidget_->rect());
    lassoOverlay_->onLassoComplete = [this](const std::vector<QPoint>& pts,
                                             Qt::KeyboardModifiers mods) {
        onLassoDrawn(pts, mods);
    };
    vtkWidget_->installEventFilter(this);   // resize overlay with the widget

    // ── Bridge VTK interaction events to Qt slots ────────────────────────────
    //    vtkCallbackCommand carries a raw pointer to this MainWindow; safe
    //    because the observer is removed when iren is destroyed (which happens
    //    before ~MainWindow finishes).
    auto cbInteract = vtkSmartPointer<vtkCallbackCommand>::New();
    cbInteract->SetCallback([](vtkObject*, unsigned long, void* cd, void*) {
        reinterpret_cast<MainWindow*>(cd)->onCameraInteracting();
    });
    cbInteract->SetClientData(this);

    auto cbEnd = vtkSmartPointer<vtkCallbackCommand>::New();
    cbEnd->SetCallback([](vtkObject*, unsigned long, void* cd, void*) {
        reinterpret_cast<MainWindow*>(cd)->onCameraStill();
    });
    cbEnd->SetClientData(this);

    iren->AddObserver(vtkCommand::InteractionEvent, cbInteract);
    iren->AddObserver(vtkCommand::EndInteractionEvent, cbEnd);

    // ── Point cloud logic ────────────────────────────────────────────────────
    cloudPath_ = oocPath;
    cloud_ = std::make_unique<OocCloud>();
    if (!cloud_->load(oocPath)) {
        qFatal("Cannot load OOC cloud: %s", qUtf8Printable(oocPath));
    }

    lodMgr_   = std::make_unique<LodManager>(cloud_.get(), renderer_, this);
    lassoSel_ = std::make_unique<LassoSelector>(cloud_.get(), this);
    planeSel_ = std::make_unique<PlaneSelector>(cloud_.get(), this);

    connect(lassoSel_.get(), &LassoSelector::selectionComplete,
            this,            &MainWindow::onSelectionComplete);
    connect(planeSel_.get(), &PlaneSelector::selectionComplete,
            this,            &MainWindow::onPlaneSelectionComplete);

    // PointMask
    pointMask_ = std::make_unique<PointMask>();
    pointMask_->init(*cloud_);
    pointMask_->load(cloudPath_ + ".ooc1mask");
    lodMgr_->setPointMask(pointMask_.get());

    // NoiseFilter
    noiseFilter_ = std::make_unique<NoiseFilter>(cloud_.get(), this);
    connect(noiseFilter_.get(), &NoiseFilter::detectionComplete,
            this,               &MainWindow::onNoiseDetectionComplete);

#ifdef HAVE_ONNXRUNTIME
    kpconvClassifier_ = std::make_unique<KPConvClassifier>(cloud_.get(), this);
    connect(kpconvClassifier_.get(), &KPConvClassifier::classificationComplete,
            this, &MainWindow::onKPConvClassificationComplete);
    connect(kpconvClassifier_.get(), &KPConvClassifier::classificationFailed,
            this, [this](const QString& msg) {
                if (kpconvBtn_) kpconvBtn_->setEnabled(true);
                updateStatus("  ⚠ AI classify: " + msg);
            });
    connect(kpconvClassifier_.get(), &KPConvClassifier::classificationProgress,
            this, [this](int done, int total, double eta) {
                QString msg = QString("  ⏳ AI classify: tile %1/%2").arg(done).arg(total);
                if (done < total && eta > 0.5) {
                    int secs = static_cast<int>(std::round(eta));
                    msg += (secs < 60)
                        ? QString(" — ETA %1 s").arg(secs)
                        : QString(" — ETA %1 min").arg(secs / 60);
                }
                updateStatus(msg);
            });
#endif
}

// ── Toolbar ───────────────────────────────────────────────────────────────────

void MainWindow::setupToolbar()
{
    auto* tb = addToolBar("Controls");
    tb->setMovable(false);

    // Lasso toggle
    lassoBtn_ = new QPushButton("✏ Lasso");
    lassoBtn_->setCheckable(true);
    lassoBtn_->setToolTip(
        "Draw a freehand polygon; selects ALL matching points (including non-visible).\n\n"
        "Hold Shift or use ⊕ Add button to add to the current selection.\n"
        "Hold Alt  or use ⊖ Sub button to subtract from the current selection.");
    tb->addWidget(lassoBtn_);
    connect(lassoBtn_, &QPushButton::toggled, this, &MainWindow::onLassoToggled);

    // Selection combination mode — shared by ALL selection tools (Lasso, Surface, Noise).
    // ⊕ / ⊖ are persistent toggles; Shift / Alt temporarily override them.
    modeAddBtn_ = new QPushButton("⊕ Add");
    modeAddBtn_->setCheckable(true);
    modeAddBtn_->setFixedWidth(54);
    modeAddBtn_->setToolTip(
        "ADD mode (persistent): the next selection is UNIONED with the current one.\n"
        "Works across all selection tools (Lasso, Surface, Noise).\n"
        "Shift key temporarily activates Add even when this is off.");
    tb->addWidget(modeAddBtn_);
    connect(modeAddBtn_, &QPushButton::toggled, this, [this](bool on) {
        if (on && modeSubBtn_) modeSubBtn_->setChecked(false);
    });

    modeSubBtn_ = new QPushButton("⊖ Sub");
    modeSubBtn_->setCheckable(true);
    modeSubBtn_->setFixedWidth(54);
    modeSubBtn_->setToolTip(
        "SUBTRACT mode (persistent): the next selection is REMOVED from the current one.\n"
        "Works across all selection tools (Lasso, Surface, Noise).\n"
        "Alt key temporarily activates Subtract even when this is off.");
    tb->addWidget(modeSubBtn_);
    connect(modeSubBtn_, &QPushButton::toggled, this, [this](bool on) {
        if (on && modeAddBtn_) modeAddBtn_->setChecked(false);
    });

    // Clear highlight
    auto* clearBtn = new QPushButton("✗ Clear");
    tb->addWidget(clearBtn);
    connect(clearBtn, &QPushButton::clicked, this, &MainWindow::clearHighlight);

    // Mask action buttons (disabled until a selection exists)
    hideBtn_ = new QPushButton("👁 Hide");
    hideBtn_->setToolTip("Hide selected points (stored in .ooc1mask sidecar)");
    hideBtn_->setEnabled(false);
    tb->addWidget(hideBtn_);
    connect(hideBtn_, &QPushButton::clicked, this, &MainWindow::onHideSelection);

    labelBtn_ = new QPushButton("🏷 Label…");
    labelBtn_->setToolTip("Assign a name and colour to the selected points");
    labelBtn_->setEnabled(false);
    tb->addWidget(labelBtn_);
    connect(labelBtn_, &QPushButton::clicked, this, &MainWindow::onLabelSelection);

    unhideAllBtn_ = new QPushButton("↺ Unhide all");
    unhideAllBtn_->setToolTip("Clear all hidden/labeled flags from the point mask");
    unhideAllBtn_->setEnabled(false);
    tb->addWidget(unhideAllBtn_);
    connect(unhideAllBtn_, &QPushButton::clicked, this, &MainWindow::onUnhideAll);

    // Plane / connected-surface selection
    planeBtn_ = new QPushButton("▦ Surface");
    planeBtn_->setCheckable(true);
    planeBtn_->setToolTip(
        "Click a point on a planar surface to select the CONNECTED region.\n"
        "RANSAC fits a local plane; BFS grows only through adjacent nodes\n"
        "that share enough inliers — distant parallel surfaces are excluded.\n\n"
        "Use ⊕ Add / ⊖ Sub buttons to combine with an existing selection.\n"
        "Shift+click temporarily adds; Alt+click temporarily subtracts.");
    tb->addWidget(planeBtn_);
    connect(planeBtn_, &QPushButton::toggled, this, &MainWindow::onPlaneToggled);

    tb->addWidget(new QLabel("  tol:"));
    toleranceSpin_ = new QDoubleSpinBox();
    toleranceSpin_->setRange(0.001, 10.0);
    toleranceSpin_->setSingleStep(0.005);
    toleranceSpin_->setDecimals(3);
    toleranceSpin_->setValue(0.02);
    toleranceSpin_->setSuffix(" m");
    toleranceSpin_->setFixedWidth(85);
    toleranceSpin_->setToolTip(
        "Plane thickness: max distance a point may be from the fitted plane.");
    tb->addWidget(toleranceSpin_);

    tb->addWidget(new QLabel(" conn:"));
    connectSpin_ = new QDoubleSpinBox();
    connectSpin_->setRange(0.0, 20.0);
    connectSpin_->setSingleStep(0.1);
    connectSpin_->setDecimals(2);
    connectSpin_->setValue(0.30);
    connectSpin_->setSuffix(" m");
    connectSpin_->setFixedWidth(80);
    connectSpin_->setToolTip(
        "Connectivity radius: max AABB gap between adjacent nodes in the BFS.\n"
        "Increase to bridge LiDAR occlusion shadows (parked cars, pillars).");
    tb->addWidget(connectSpin_);

    tb->addSeparator();

    // SSE slider  (smaller = finer detail = more nodes rendered)
    tb->addWidget(new QLabel("  LOD detail: "));
    auto* sseSlider = new QSlider(Qt::Horizontal);
    sseSlider->setRange(1, 100);
    sseSlider->setValue(60);          // default: ~12 px — coarse overview; slide left for detail
    sseSlider->setFixedWidth(160);
    sseSlider->setToolTip("Screen-space error threshold (px). Low = more detail.");
    tb->addWidget(sseSlider);
    connect(sseSlider, &QSlider::valueChanged, this, &MainWindow::onSSEChanged);
    onSSEChanged(sseSlider->value());

    tb->addSeparator();

    // Noise filter
    noiseBtn_ = new QPushButton("⚡ Noise…");
    noiseBtn_->setToolTip(
        "Detect sparse and blob-shaped points (noise / people ghosts).\n"
        "Pass 1: node density anomaly (no I/O).\n"
        "Pass 2: PCA blob classification per leaf node.");
    tb->addWidget(noiseBtn_);
    connect(noiseBtn_, &QPushButton::clicked, this, &MainWindow::onNoiseClicked);

    tb->addSeparator();

#ifdef HAVE_ONNXRUNTIME
    // KPConv semantic classification
    kpconvBtn_ = new QPushButton("🤖 AI Classify…");
    kpconvBtn_->setCheckable(true);
    kpconvBtn_->setToolTip(
        "Click a point to semantically classify a 10 m sphere using KPConv\n"
        "(Paris-Lille-3D, 10 classes: ground, buildings, poles, cars, …).\n\n"
        "Results are shown per class. Pick a class in the dialog to\n"
        "make it the active selection for Hide / Label.");
    tb->addWidget(kpconvBtn_);
    connect(kpconvBtn_, &QPushButton::toggled, this, &MainWindow::onKPConvToggled);

    tb->addSeparator();
#endif

    // Density toggle
    densityBtn_ = new QPushButton("◈ Density");
    densityBtn_->setCheckable(true);
    densityBtn_->setToolTip(
        "Color points by local density (pts per cubic unit, log scale).\n"
        "First click computes and caches the density map.");
    tb->addWidget(densityBtn_);
    connect(densityBtn_, &QPushButton::toggled, this, &MainWindow::onDensityToggled);

    // Colour scale bar (hidden until density mode is on)
    auto* scaleWidget = new DensityScaleWidget();
    densityScale_ = scaleWidget;
    densityScale_->setVisible(false);
    tb->addWidget(densityScale_);

    tb->addSeparator();

    // Status label
    statusLabel_ = new QLabel("  Loading...");
    statusLabel_->setMinimumWidth(400);
    tb->addWidget(statusLabel_);
}

// ── Camera event handlers ─────────────────────────────────────────────────────

void MainWindow::onCameraInteracting()
{
    lodMgr_->setInteracting(true);
    stillTimer_->start();   // (re)start debounce
    lodMgr_->updateScene();
    renderWin_->Render();
    updateStatus();
}

void MainWindow::onCameraStill()
{
    lodMgr_->setInteracting(false);
    lodMgr_->updateScene();
    renderWin_->Render();
    updateStatus();
}

void MainWindow::onSSEChanged(int val)
{
    // Map slider 1..100 → SSE 0.5..20 px (log-ish)
    curSSE_ = 0.5f + (val - 1) * 19.5f / 99.0f;
    if (lodMgr_) {
        lodMgr_->setSSEpx(curSSE_);
        lodMgr_->updateScene();
        renderWin_->Render();
        updateStatus();
    }
}

// ── Lasso interaction ─────────────────────────────────────────────────────────

void MainWindow::onDensityToggled(bool on)
{
    if (!cloud_ || !lodMgr_) return;

    if (on) {
        if (!densityMap_) {
            densityMap_ = std::make_unique<DensityMap>();
            const QString sidecar = cloudPath_ + ".dens";
            if (!densityMap_->load(sidecar)) {
                densityMap_->compute(*cloud_);
                densityMap_->save(sidecar);   // cache for next session
            }
        }
        if (densityScale_) {
            static_cast<DensityScaleWidget*>(densityScale_)
                ->setRange(densityMap_->minDensity(), densityMap_->maxDensity());
            densityScale_->setVisible(true);
        }
        lodMgr_->setColorMode(LodManager::ColorMode::Density, densityMap_.get());
    } else {
        if (densityScale_) densityScale_->setVisible(false);
        lodMgr_->setColorMode(LodManager::ColorMode::Rgb);
    }

    lodMgr_->updateScene();
    renderWin_->Render();
}

void MainWindow::onLassoToggled(bool on)
{
    lassoOverlay_->setActive(on);
    updateStatus(on ? QStringLiteral("  ✏ Draw lasso  (use ⊕/⊖ buttons or Shift/Alt to combine with existing selection)...") : QString());
}

// Resize the Qt overlay to track the VTK widget.
// Also intercepts left-click when planePicking_ is active so that the camera
// interactor does not start a rotation drag.
bool MainWindow::eventFilter(QObject* obj, QEvent* ev)
{
    if (obj == vtkWidget_ && ev->type() == QEvent::Resize && lassoOverlay_)
        lassoOverlay_->setGeometry(vtkWidget_->rect());

    if (obj == vtkWidget_ && planePicking_
        && ev->type() == QEvent::MouseButtonPress) {
        auto* me = static_cast<QMouseEvent*>(ev);
        if (me->button() == Qt::LeftButton) {
            planePicking_ = false;
            if (planeBtn_) planeBtn_->setChecked(false);
            onPlanePick(me->position(), me->modifiers());
            return true;   // consume: prevents VTK camera drag
        }
    }

#ifdef HAVE_ONNXRUNTIME
    if (obj == vtkWidget_ && kpconvPicking_
        && ev->type() == QEvent::MouseButtonPress) {
        auto* me = static_cast<QMouseEvent*>(ev);
        if (me->button() == Qt::LeftButton) {
            kpconvPicking_ = false;
            if (kpconvBtn_) kpconvBtn_->setChecked(false);

            const double dpr = vtkWidget_->devicePixelRatioF();
            int* sz = renderWin_->GetSize();
            int vtkX = static_cast<int>(std::lround(me->position().x() * dpr));
            int vtkY = sz[1] - static_cast<int>(std::lround(me->position().y() * dpr));

            vtkNew<vtkPointPicker> picker;
            picker->SetTolerance(0.005);
            if (!picker->Pick(vtkX, vtkY, 0, renderer_)) {
                updateStatus("  ⚠ AI classify: no point picked — click closer to a visible point.");
                return true;
            }
            double* wp = picker->GetPickPosition();
            if (kpconvBtn_) kpconvBtn_->setEnabled(false);
            updateStatus("  ⏳ AI classify: running KPConv inference…");
            kpconvClassifier_->startClassification(
                static_cast<float>(wp[0]),
                static_cast<float>(wp[1]),
                static_cast<float>(wp[2]),
                10.0f);
            return true;
        }
    }
#endif

    return QMainWindow::eventFilter(obj, ev);
}

void MainWindow::onLassoDrawn(const std::vector<QPoint>& qtPts,
                              Qt::KeyboardModifiers mods)
{
    if (lassoSel_->isRunning()) {
        updateStatus("  ⚠ Selection already running, please wait...");
        return;
    }

    lassoOverlay_->setActive(false);
    if (lassoBtn_) lassoBtn_->setChecked(false);

    if (qtPts.size() < 3) return;

    pendingLassoMode_ = currentMode(mods);

    // Convert Qt widget-logical coords (origin top-left, y from top) → VTK
    // display coords (device pixels, y from bottom-left).
    int*  sz  = renderWin_->GetSize();
    const double dpr = vtkWidget_->devicePixelRatioF();
    const int H = sz[1];

    std::vector<std::array<int,2>> poly;
    poly.reserve(qtPts.size());
    for (const QPoint& p : qtPts) {
        int x = static_cast<int>(std::lround(p.x() * dpr));
        int y = H - static_cast<int>(std::lround(p.y() * dpr));
        poly.push_back({x, y});
    }

    const char* modeStr = (pendingLassoMode_ == SelectionMode::Add)      ? " [+add]"
                        : (pendingLassoMode_ == SelectionMode::Subtract)  ? " [-sub]"
                        : "";
    auto* cam = renderer_->GetActiveCamera();
    updateStatus(QString("  ⏳ Querying full cloud%1...").arg(modeStr));
    lassoSel_->startSelection(poly, cam, sz[0], sz[1]);
}

// ── Plane selection ───────────────────────────────────────────────────────────

void MainWindow::onPlaneToggled(bool on)
{
    planePicking_ = on;
    if (on) {
        if (lassoOverlay_) lassoOverlay_->setActive(false);
        if (lassoBtn_)     lassoBtn_->setChecked(false);
        updateStatus("  ▦ Click surface  (use ⊕/⊖ or Shift/Alt to combine with existing selection)...");
    } else {
        planePicking_ = false;
        updateStatus();
    }
}

void MainWindow::onPlanePick(QPointF pos, Qt::KeyboardModifiers mods)
{
    if (planeSel_->isRunning()) {
        updateStatus("  ⚠ Surface selection already running, please wait...");
        return;
    }

    pendingPlaneMode_ = currentMode(mods);

    const double dpr = vtkWidget_->devicePixelRatioF();
    int* sz = renderWin_->GetSize();
    int vtkX = static_cast<int>(std::lround(pos.x() * dpr));
    int vtkY = sz[1] - static_cast<int>(std::lround(pos.y() * dpr));

    vtkNew<vtkPointPicker> picker;
    picker->SetTolerance(0.005);
    if (!picker->Pick(vtkX, vtkY, 0, renderer_)) {
        updateStatus("  ⚠ No point picked — click closer to a visible point.");
        return;
    }

    double* wp = picker->GetPickPosition();
    float tol  = static_cast<float>(toleranceSpin_->value());
    float conn = static_cast<float>(connectSpin_->value());

    const char* modeStr = (pendingPlaneMode_ == SelectionMode::Add)      ? " [+add]"
                        : (pendingPlaneMode_ == SelectionMode::Subtract) ? " [-sub]"
                        : "";
    updateStatus(QString("  ⏳ RANSAC + region growing%1...").arg(modeStr));

    planeSel_->startSelection(
        static_cast<float>(wp[0]),
        static_cast<float>(wp[1]),
        static_cast<float>(wp[2]),
        tol, conn);
}

void MainWindow::onPlaneSelectionComplete(SelectionResult result)
{
    const SelectionMode mode = pendingPlaneMode_;
    switch (mode) {
        case SelectionMode::New:      lastSelection_ = std::move(result); break;
        case SelectionMode::Add:      mergeSelection(lastSelection_, result); break;
        case SelectionMode::Subtract: subtractSelection(lastSelection_, result); break;
    }

    if (hideBtn_)  hideBtn_->setEnabled(!lastSelection_.byNode.empty());
    if (labelBtn_) labelBtn_->setEnabled(!lastSelection_.byNode.empty());

    const char* modeStr = (mode == SelectionMode::Add)      ? " [+add]"
                        : (mode == SelectionMode::Subtract)  ? " [-sub]"
                        : "";
    highlightSelection(lastSelection_);
    updateStatus(
        QString("  ▦ Surface%1: %2 pts in %3 nodes  — Hide or Label")
            .arg(modeStr)
            .arg(lastSelection_.totalSelected)
            .arg(lastSelection_.byNode.size()));
}

void MainWindow::mergeSelection(SelectionResult& base, const SelectionResult& add)
{
    for (const auto& [nodeIdx, newIdxs] : add.byNode) {
        auto& existing = base.byNode[nodeIdx];
        existing.insert(existing.end(), newIdxs.begin(), newIdxs.end());
        std::sort(existing.begin(), existing.end());
        existing.erase(std::unique(existing.begin(), existing.end()), existing.end());
    }
    base.totalSelected = 0;
    for (const auto& [_, v] : base.byNode) base.totalSelected += v.size();
}

void MainWindow::subtractSelection(SelectionResult& base, const SelectionResult& sub)
{
    for (const auto& [nodeIdx, subIdxs] : sub.byNode) {
        auto it = base.byNode.find(nodeIdx);
        if (it == base.byNode.end()) continue;
        std::unordered_set<uint32_t> toRemove(subIdxs.begin(), subIdxs.end());
        auto& existing = it->second;
        existing.erase(
            std::remove_if(existing.begin(), existing.end(),
                           [&](uint32_t i) { return toRemove.count(i) > 0; }),
            existing.end());
        if (existing.empty()) base.byNode.erase(it);
    }
    base.totalSelected = 0;
    for (const auto& [_, v] : base.byNode) base.totalSelected += v.size();
}

MainWindow::SelectionMode MainWindow::currentMode(Qt::KeyboardModifiers mods) const
{
    if (mods & Qt::ShiftModifier) return SelectionMode::Add;
    if (mods & Qt::AltModifier)   return SelectionMode::Subtract;
    if (modeAddBtn_ && modeAddBtn_->isChecked()) return SelectionMode::Add;
    if (modeSubBtn_ && modeSubBtn_->isChecked()) return SelectionMode::Subtract;
    return SelectionMode::New;
}

void MainWindow::onSelectionComplete(SelectionResult result)
{
    const SelectionMode mode = pendingLassoMode_;
    switch (mode) {
        case SelectionMode::New:      lastSelection_ = std::move(result); break;
        case SelectionMode::Add:      mergeSelection(lastSelection_, result); break;
        case SelectionMode::Subtract: subtractSelection(lastSelection_, result); break;
    }

    if (hideBtn_)  hideBtn_->setEnabled(!lastSelection_.byNode.empty());
    if (labelBtn_) labelBtn_->setEnabled(!lastSelection_.byNode.empty());

    int loadedNodes = 0;
    for (auto& [idx, _] : lastSelection_.byNode) {
        uint32_t cnt = 0;
        if (lodMgr_->getNodeData(idx, cnt)) ++loadedNodes;
    }

    const char* modeStr = (mode == SelectionMode::Add)      ? " [+add]"
                        : (mode == SelectionMode::Subtract)  ? " [-sub]"
                        : "";
    highlightSelection(lastSelection_);
    updateStatus(
        QString("  ✔ Lasso%1: %2 pts in %3 nodes (%4 loaded)  — Hide or Label")
            .arg(modeStr)
            .arg(lastSelection_.totalSelected)
            .arg(lastSelection_.byNode.size())
            .arg(loadedNodes));
}

// ── Selection highlight ───────────────────────────────────────────────────────
//   Builds a bright-yellow vtkPolyData from the selected points that are
//   currently in the LOD cache (loaded from disk during this session).
//   Points in unloaded nodes are counted in the status bar but not shown
//   (loading them all would defeat the out-of-core purpose).

void MainWindow::highlightSelection(const SelectionResult& result,
                                    uint8_t hr, uint8_t hg, uint8_t hb)
{
    // Show only points already in the LOD cache; uncached points are counted
    // in the status bar but not visualised (loading all would defeat OOC purpose).
    vtkIdType total = 0;
    for (auto& [nodeIdx, localIdxs] : result.byNode) {
        uint32_t cnt = 0;
        if (lodMgr_->getNodeData(nodeIdx, cnt))
            total += static_cast<vtkIdType>(localIdxs.size());
    }
    if (total == 0) return;

    auto vtk_pts = vtkSmartPointer<vtkPoints>::New();
    vtk_pts->SetNumberOfPoints(total);

    auto cols = vtkSmartPointer<vtkUnsignedCharArray>::New();
    cols->SetNumberOfComponents(3);
    cols->SetName("Colors");
    cols->SetNumberOfTuples(total);

    const unsigned char kColor[3] = {hr, hg, hb};
    vtkIdType k = 0;
    for (auto& [nodeIdx, localIdxs] : result.byNode) {
        uint32_t cnt = 0;
        const Point3f* pts = lodMgr_->getNodeData(nodeIdx, cnt);
        if (!pts) continue;
        for (uint32_t li : localIdxs) {
            const Point3f& p = pts[li];
            vtk_pts->SetPoint(k, p.x, p.y, p.z);
            cols->SetTypedTuple(k, kColor);
            ++k;
        }
    }

    // Single poly-vertex cell (same approach as main cloud actor)
    auto conn = vtkSmartPointer<vtkIdTypeArray>::New();
    conn->SetNumberOfTuples(k);
    std::iota(conn->GetPointer(0), conn->GetPointer(0) + k, vtkIdType(0));

    auto offsets = vtkSmartPointer<vtkIdTypeArray>::New();
    offsets->SetNumberOfTuples(2);
    offsets->SetValue(0, 0);
    offsets->SetValue(1, k);

    auto verts = vtkSmartPointer<vtkCellArray>::New();
    verts->SetData(offsets, conn);

    auto selPoly = vtkSmartPointer<vtkPolyData>::New();
    selPoly->SetPoints(vtk_pts);
    selPoly->SetVerts(verts);
    selPoly->GetPointData()->SetScalars(cols);

    auto selMapper = vtkSmartPointer<vtkPolyDataMapper>::New();
    selMapper->SetInputData(selPoly);
    selMapper->SetScalarVisibility(true);
    selMapper->SetColorModeToDirectScalars();

    if (!selActor_) {
        selActor_ = vtkSmartPointer<vtkActor>::New();
        renderer_->AddActor(selActor_);
    }
    selActor_->SetMapper(selMapper);
    selActor_->GetProperty()->SetRepresentationToPoints();
    selActor_->GetProperty()->SetPointSize(4.0f);
    selActor_->GetProperty()->LightingOff();
    renderWin_->Render();
}

void MainWindow::clearHighlight()
{
    if (selActor_) {
        renderer_->RemoveActor(selActor_);
        selActor_ = nullptr;
        renderWin_->Render();
    }
    updateStatus();
}

// ── Status bar ────────────────────────────────────────────────────────────────

void MainWindow::updateStatus(const QString& extra)
{
    if (!statusLabel_) return;
    if (!extra.isEmpty()) { statusLabel_->setText(extra); return; }

    if (lodMgr_) {
        int nodes = lodMgr_->visibleNodes();
        int pts   = lodMgr_->visiblePoints();
        float sse = curSSE_;
        statusLabel_->setText(
            QString("  Nodes visible: %1 | Points: %2k | SSE: %3 px")
                .arg(nodes)
                .arg(pts / 1000)
                .arg(static_cast<double>(sse), 0, 'f', 1));
    }
}

// ═════════════════════════════════════════════════════════════════════════════
// Mask actions
// ═════════════════════════════════════════════════════════════════════════════

void MainWindow::saveMask()
{
    if (!pointMask_ || !lodMgr_) return;
    pointMask_->save(cloudPath_ + ".ooc1mask");
    if (unhideAllBtn_) unhideAllBtn_->setEnabled(!pointMask_->isEmpty());
    lodMgr_->maskChanged();
    lodMgr_->updateScene();
    renderWin_->Render();
}

void MainWindow::onHideSelection()
{
    if (!pointMask_ || lastSelection_.byNode.empty()) return;
    pointMask_->applyFlags(lastSelection_, kFlagHidden);
    clearHighlight();
    lastSelection_ = {};
    if (hideBtn_)  hideBtn_->setEnabled(false);
    if (labelBtn_) labelBtn_->setEnabled(false);
    saveMask();
    updateStatus(QString("  👁 Points hidden and saved to sidecar."));
}

void MainWindow::onLabelSelection()
{
    if (!pointMask_ || lastSelection_.byNode.empty()) return;

    int labelId = pointMask_->nextFreeLabel();
    if (labelId < 0) {
        updateStatus("  ⚠ All 64 label slots are full.");
        return;
    }

    // Ask for label name
    bool ok = false;
    QString name = QInputDialog::getText(this, "Label name",
                                         "Name for this surface:",
                                         QLineEdit::Normal, {}, &ok);
    if (!ok || name.trimmed().isEmpty()) return;

    // Ask for label colour
    QColor col = QColorDialog::getColor(
        QColor(pointMask_->label(labelId).r,
               pointMask_->label(labelId).g,
               pointMask_->label(labelId).b),
        this, "Label colour");
    if (!col.isValid()) return;

    // Write label definition
    LabelDef& ld = pointMask_->label(labelId);
    QByteArray nameBytes = name.trimmed().toUtf8();
    std::strncpy(ld.name, nameBytes.constData(), sizeof(ld.name) - 1);
    ld.name[sizeof(ld.name) - 1] = '\0';
    ld.r = static_cast<uint8_t>(col.red());
    ld.g = static_cast<uint8_t>(col.green());
    ld.b = static_cast<uint8_t>(col.blue());

    pointMask_->applyFlags(lastSelection_, makeLabel(static_cast<uint8_t>(labelId)));
    clearHighlight();
    lastSelection_ = {};
    if (hideBtn_)  hideBtn_->setEnabled(false);
    if (labelBtn_) labelBtn_->setEnabled(false);
    saveMask();
    updateStatus(QString("  🏷 Labeled %1 pts as \"%2\".")
                     .arg(lastSelection_.totalSelected)
                     .arg(name.trimmed()));
}

void MainWindow::onUnhideAll()
{
    if (!pointMask_) return;
    pointMask_->clearAll();
    clearHighlight();
    lastSelection_ = {};
    if (hideBtn_)      hideBtn_->setEnabled(false);
    if (labelBtn_)     labelBtn_->setEnabled(false);
    if (unhideAllBtn_) unhideAllBtn_->setEnabled(false);
    saveMask();
    updateStatus("  ↺ All flags cleared.");
}

// ── Noise filter ──────────────────────────────────────────────────────────────

void MainWindow::onNoiseClicked()
{
    if (!noiseFilter_ || noiseFilter_->isRunning()) {
        updateStatus("  ⚠ Noise detection already running, please wait…");
        return;
    }
    updateStatus("  ⏳ Analysing noise (pass 1: density, pass 2: PCA)…");
    noiseBtn_->setEnabled(false);
    noiseFilter_->startDetection(/*densitySigma=*/2.0f, /*blobRatioMin=*/0.10f);
}

void MainWindow::onNoiseDetectionComplete(SelectionResult result)
{
    noiseBtn_->setEnabled(true);
    if (result.byNode.empty()) {
        updateStatus("  ✔ No anomalous points detected.");
        return;
    }
    lastSelection_ = result;
    if (hideBtn_)  hideBtn_->setEnabled(true);
    if (labelBtn_) labelBtn_->setEnabled(true);
    // Orange highlight to distinguish from lasso/plane (yellow)
    highlightSelection(result, 255, 120, 0);
    updateStatus(
        QString("  ⚡ %1 pts flagged in %2 nodes — click Hide or Label")
            .arg(result.totalSelected)
            .arg(result.byNode.size()));
}

// ── KPConv AI classifier ──────────────────────────────────────────────────────
#ifdef HAVE_ONNXRUNTIME
#include <QDialog>
#include <QListWidget>
#include <QDialogButtonBox>
#include <QVBoxLayout>
#include <QSettings>
#include <QDir>
#include <QFileDialog>

void MainWindow::onKPConvToggled(bool on)
{
    if (!on) {
        kpconvPicking_ = false;
        updateStatus();
        return;
    }

    // Resolve model path: use saved setting, or ask the user once.
    QSettings settings("OocViewer", "OocViewer");
    QString modelPath = settings.value("kpconv/modelPath").toString();

    if (modelPath.isEmpty() || !QFileInfo::exists(modelPath)) {
        modelPath = QFileDialog::getOpenFileName(
            this,
            "Select KPConv ONNX model",
            modelPath.isEmpty() ? QDir::homePath() : QFileInfo(modelPath).path(),
            "ONNX model (*.onnx);;All files (*)");
        if (modelPath.isEmpty()) {
            // User cancelled — uncheck the button
            if (kpconvBtn_) kpconvBtn_->setChecked(false);
            return;
        }
        settings.setValue("kpconv/modelPath", modelPath);
    }

    kpconvClassifier_->setModelPath(modelPath);

    if (lassoOverlay_) lassoOverlay_->setActive(false);
    if (lassoBtn_)     lassoBtn_->setChecked(false);
    if (planeBtn_)     planeBtn_->setChecked(false);
    planePicking_  = false;
    kpconvPicking_ = true;
    updateStatus("  🤖 Click a point to classify the surrounding 10 m sphere with KPConv…");
}

void MainWindow::onKPConvClassificationComplete(std::vector<SelectionResult> perClass)
{
    if (kpconvBtn_) kpconvBtn_->setEnabled(true);

    kpconvPerClass_ = std::move(perClass);

    // Count points per class
    int total = 0;
    for (auto& sr : kpconvPerClass_) total += sr.totalSelected;
    if (total == 0) {
        updateStatus("  ⚠ AI classify: no points classified.");
        return;
    }

    // Build a colour-coded multi-actor overlay, one per class
    if (selActor_) {
        renderer_->RemoveActor(selActor_);
        selActor_ = nullptr;
    }
    for (int c = 0; c < KPConvClassifier::NUM_CLASSES; ++c) {
        const SelectionResult& sr = kpconvPerClass_[c];
        if (sr.totalSelected == 0) continue;
        uint8_t r, g, b;
        KPConvClassifier::classColor(c, r, g, b);
        highlightSelection(sr, r, g, b);
    }

    // Show a class-picker dialog
    auto* dlg  = new QDialog(this);
    dlg->setWindowTitle("KPConv classification — pick a class");
    auto* list = new QListWidget(dlg);

    for (int c = 0; c < KPConvClassifier::NUM_CLASSES; ++c) {
        const SelectionResult& sr = kpconvPerClass_[c];
        if (sr.totalSelected == 0) continue;
        uint8_t r, g, b;
        KPConvClassifier::classColor(c, r, g, b);
        auto* item = new QListWidgetItem(
            QString("%1  (%2 pts)")
                .arg(KPConvClassifier::className(c))
                .arg(sr.totalSelected));
        item->setData(Qt::UserRole, c);
        item->setBackground(QColor(r, g, b, 80));
        list->addItem(item);
    }
    list->setCurrentRow(0);

    auto* btns = new QDialogButtonBox(
        QDialogButtonBox::Ok | QDialogButtonBox::Cancel, dlg);
    auto* lay = new QVBoxLayout(dlg);
    lay->addWidget(new QLabel("Select which class to use as active selection:", dlg));
    lay->addWidget(list);
    lay->addWidget(btns);

    connect(btns, &QDialogButtonBox::accepted, dlg, &QDialog::accept);
    connect(btns, &QDialogButtonBox::rejected, dlg, &QDialog::reject);

    if (dlg->exec() == QDialog::Accepted && list->currentItem()) {
        int chosenClass = list->currentItem()->data(Qt::UserRole).toInt();
        lastSelection_ = kpconvPerClass_[chosenClass];

        if (hideBtn_)  hideBtn_->setEnabled(!lastSelection_.byNode.empty());
        if (labelBtn_) labelBtn_->setEnabled(!lastSelection_.byNode.empty());

        uint8_t cr, cg, cb;
        KPConvClassifier::classColor(chosenClass, cr, cg, cb);
        // Re-draw with only the chosen class highlighted in its colour
        if (selActor_) { renderer_->RemoveActor(selActor_); selActor_ = nullptr; }
        highlightSelection(lastSelection_, cr, cg, cb);

        updateStatus(
            QString("  🤖 KPConv [%1]: %2 pts — Hide or Label")
                .arg(KPConvClassifier::className(chosenClass))
                .arg(lastSelection_.totalSelected));
    } else {
        // User cancelled — clear the overlay
        if (selActor_) { renderer_->RemoveActor(selActor_); selActor_ = nullptr; }
        renderWin_->Render();
        updateStatus();
    }
    dlg->deleteLater();
}
#endif

// ═════════════════════════════════════════════════════════════════════════════
// File-open support  (added after initial implementation)
// ═════════════════════════════════════════════════════════════════════════════
#include "CloudReader.h"
#include <QMenuBar>
#include <QMenu>
#include <QAction>
#include <QFileDialog>
#include <QProgressDialog>
#include <QMessageBox>
#include <QtConcurrent/QtConcurrent>
#include <QFuture>
#include <QThreadPool>
#include <QApplication>
#include <cmath>
#include <numeric>

// ── setupMenuBar ─────────────────────────────────────────────────────────────
void MainWindow::setupMenuBar()
{
    auto* fileMenu = menuBar()->addMenu("&File");

    auto* openAct = fileMenu->addAction("&Open cloud…",
                                         QKeySequence::Open,
                                         this, &MainWindow::onOpenFile);
    openAct->setToolTip("Open .ooc, .las"
#ifdef HAVE_E57
        ", .e57"
#endif
#ifdef HAVE_PDAL
        ", .laz"
#endif
    );

    fileMenu->addSeparator();
#ifdef HAVE_ONNXRUNTIME
    fileMenu->addAction("Set AI model (KPConv)…", this, [this] {
        QSettings settings("OocViewer", "OocViewer");
        QString current = settings.value("kpconv/modelPath").toString();
        QString path = QFileDialog::getOpenFileName(
            this, "Select KPConv ONNX model",
            current.isEmpty() ? QDir::homePath() : QFileInfo(current).path(),
            "ONNX model (*.onnx);;All files (*)");
        if (!path.isEmpty()) {
            settings.setValue("kpconv/modelPath", path);
            if (kpconvClassifier_) kpconvClassifier_->setModelPath(path);
            updateStatus("  🤖 AI model set: " + QFileInfo(path).fileName());
        }
    });
    fileMenu->addSeparator();
#endif
    fileMenu->addAction("&Quit", QKeySequence::Quit, qApp, &QApplication::quit);
}

// ── onOpenFile ────────────────────────────────────────────────────────────────
void MainWindow::onOpenFile()
{
    QString filter =
        "Point clouds (*.ooc *.las"
#ifdef HAVE_E57
        " *.e57"
#endif
#ifdef HAVE_PDAL
        " *.laz"
#endif
        ");;"
        "OOC octree (*.ooc);;"
        "LAS (*.las)"
#ifdef HAVE_E57
        ";;E57 (*.e57)"
#endif
#ifdef HAVE_PDAL
        ";;LAZ compressed (*.laz)"
#endif
    ;

    QString chosen = QFileDialog::getOpenFileName(
        this, "Open point cloud", {}, filter);
    if (chosen.isEmpty()) return;

    QString ext = QFileInfo(chosen).suffix().toLower();
    QString oocPath;

    if (ext == "ooc") {
        oocPath = chosen;
    } else if (CloudReader::canRead(chosen)) {
        // Convert raw file to .ooc with a progress dialog
        QString dest = QFileInfo(chosen).path() + "/" +
                       QFileInfo(chosen).completeBaseName() + ".ooc";

        if (QFileInfo::exists(dest)) {
            auto btn = QMessageBox::question(this, "Re-import?",
                QString("%1 already exists. Use it?")
                    .arg(QFileInfo(dest).fileName()));
            if (btn == QMessageBox::Yes) { oocPath = dest; }
        }

        if (oocPath.isEmpty()) {
            // ── Peek at file header to decide read strategy ──────────────────
            BboxInfo bbox = CloudReader::peekBbox(chosen);

            // Streaming threshold: use sector-based build when estimated RAM
            // usage of a full in-memory load would exceed ~1.5 GB.
            constexpr int64_t STREAM_THRESHOLD_BYTES = 1'500'000'000LL;
            bool useStreaming = bbox.valid
                && bbox.estimatedPoints * static_cast<int64_t>(sizeof(Point3f))
                   > STREAM_THRESHOLD_BYTES;

            QProgressDialog dlg(
                "Reading " + QFileInfo(chosen).fileName() + "…",
                "Cancel", 0, 100, this);
            dlg.setWindowModality(Qt::WindowModal);
            dlg.setMinimumDuration(0);
            dlg.show();
            QApplication::processEvents();

            std::atomic<int64_t> readPts{0}, totalPts{1};
            std::atomic<bool>    inBuildPhase{false};
            QString err; bool ok = false;

            QFuture<void> fut = QtConcurrent::run([&] {
                OocCloud tmpCloud;

                if (useStreaming) {
                    // Single-pass streaming build: bins into sector temp files,
                    // then builds each sector in-memory. Peak RAM ≈ N/8 × 16 B.
                    auto readerFn = [&](OocCloud::BatchCb cb, QString* e) {
                        return CloudReader::read(chosen,
                            [&](std::vector<Point3f>&& batch, int64_t total) {
                                if (total > 0) totalPts.store(total);
                                readPts.fetch_add(static_cast<int64_t>(batch.size()));
                                cb(std::move(batch), total);
                            }, e);
                    };
                    ok = tmpCloud.buildStreaming(dest, bbox.bmin, bbox.bmax,
                                                readerFn, &err);
                } else {
                    // In-memory build: accumulate all points, then sort octree.
                    std::vector<Point3f> allPts;
                    if (bbox.estimatedPoints > 0)
                        allPts.reserve(static_cast<size_t>(bbox.estimatedPoints));

                    ok = CloudReader::read(chosen,
                        [&](std::vector<Point3f>&& batch, int64_t total) {
                            if (total > 0) totalPts.store(total);
                            readPts.fetch_add(static_cast<int64_t>(batch.size()));
                            allPts.insert(allPts.end(),
                                std::make_move_iterator(batch.begin()),
                                std::make_move_iterator(batch.end()));
                        }, &err);

                    if (ok && !allPts.empty()) {
                        inBuildPhase.store(true);
                        ok = tmpCloud.build(dest, std::move(allPts));
                        if (!ok) err = "OocCloud::build() failed";
                    }
                }
            });

            while (fut.isRunning()) {
                QApplication::processEvents(QEventLoop::AllEvents, 30);
                if (dlg.wasCanceled()) { fut.waitForFinished(); return; }
                if (inBuildPhase.load()) {
                    dlg.setLabelText("Building octree…");
                    dlg.setValue(85);
                } else if (useStreaming) {
                    dlg.setLabelText("Streaming & building…");
                    auto tot = totalPts.load();
                    dlg.setValue(tot > 0 ? int(readPts.load() * 95 / tot) : 0);
                } else {
                    auto tot = totalPts.load();
                    dlg.setValue(tot > 0 ? int(readPts.load() * 80 / tot) : 0);
                }
            }
            fut.waitForFinished();

            if (!ok) {
                QMessageBox::critical(this, "Import error",
                    err.isEmpty() ? "Unknown error" : err);
                return;
            }
            dlg.setValue(100);
            oocPath = dest;
        }
    } else {
        QMessageBox::warning(this, "Unsupported",
            "Cannot read " + QFileInfo(chosen).suffix().toUpper() +
            " files with the current build.");
        return;
    }

    openCloud(oocPath);
}

// ── fitCamera ─────────────────────────────────────────────────────────────────
void MainWindow::fitCamera()
{
    const float* bmin = cloud_->globalBmin();
    const float* bmax = cloud_->globalBmax();
    double cx = (bmin[0]+bmax[0])*.5, cy = (bmin[1]+bmax[1])*.5, cz = (bmin[2]+bmax[2])*.5;
    double dx = bmax[0]-bmin[0], dy = bmax[1]-bmin[1], dz = bmax[2]-bmin[2];
    double diag = std::sqrt(dx*dx + dy*dy + dz*dz);

    auto* cam = renderer_->GetActiveCamera();
    cam->SetFocalPoint(cx, cy, cz);
    cam->SetPosition(cx, cy - diag * 1.5, cz + diag * 0.4);
    cam->SetViewUp(0, 0, 1);
    renderer_->ResetCameraClippingRange();
}

// ── openCloud ─────────────────────────────────────────────────────────────────
//   Replaces the currently loaded cloud with a new one from oocPath.
//   Safe to call while viewing an existing cloud.
void MainWindow::openCloud(const QString& oocPath)
{
    // Clear selection highlight if present
    clearHighlight();

    // Stop all subsystems that hold raw cloud pointers.
    // Background lambdas may still be alive on the thread pool — drain them
    // BEFORE destroying cloud_ to avoid use-after-free.
    lodMgr_.reset();
    lassoSel_.reset();
    planeSel_.reset();
    noiseFilter_.reset();
    pointMask_.reset();
    planePicking_ = false;
    if (planeBtn_) planeBtn_->setChecked(false);
#ifdef HAVE_ONNXRUNTIME
    kpconvClassifier_.reset();
    kpconvPerClass_.clear();
    kpconvPicking_ = false;
    if (kpconvBtn_) { kpconvBtn_->setChecked(false); kpconvBtn_->setEnabled(true); }
#endif
    QThreadPool::globalInstance()->waitForDone();

    // Reset density state for the new cloud
    densityMap_.reset();
    if (densityBtn_)  densityBtn_->setChecked(false);
    if (densityScale_) densityScale_->setVisible(false);

    // Reload cloud metadata
    cloudPath_ = oocPath;
    cloud_ = std::make_unique<OocCloud>();
    if (!cloud_->load(oocPath)) {
        QMessageBox::critical(this, "Load error", "Cannot load: " + oocPath);
        cloud_.reset();
        return;
    }

    // Recreate all subsystems for the new cloud
    lodMgr_   = std::make_unique<LodManager>(cloud_.get(), renderer_, this);
    lassoSel_ = std::make_unique<LassoSelector>(cloud_.get(), this);
    planeSel_ = std::make_unique<PlaneSelector>(cloud_.get(), this);
    connect(lassoSel_.get(), &LassoSelector::selectionComplete,
            this,            &MainWindow::onSelectionComplete);
    connect(planeSel_.get(), &PlaneSelector::selectionComplete,
            this,            &MainWindow::onPlaneSelectionComplete);

    // ── PointMask: init from metadata, then try to load existing sidecar ──────
    pointMask_ = std::make_unique<PointMask>();
    pointMask_->init(*cloud_);
    pointMask_->load(cloudPath_ + ".ooc1mask");   // no-op if file absent
    lodMgr_->setPointMask(pointMask_.get());
    if (unhideAllBtn_) unhideAllBtn_->setEnabled(!pointMask_->isEmpty());

    // ── NoiseFilter ────────────────────────────────────────────────────────────
    noiseFilter_ = std::make_unique<NoiseFilter>(cloud_.get(), this);
    connect(noiseFilter_.get(), &NoiseFilter::detectionComplete,
            this,               &MainWindow::onNoiseDetectionComplete);
    if (noiseBtn_) noiseBtn_->setEnabled(true);

#ifdef HAVE_ONNXRUNTIME
    // ── KPConv classifier ───────────────────────────────────────────────────
    {
        kpconvClassifier_ = std::make_unique<KPConvClassifier>(cloud_.get(), this);
        connect(kpconvClassifier_.get(), &KPConvClassifier::classificationComplete,
                this, &MainWindow::onKPConvClassificationComplete);
        connect(kpconvClassifier_.get(), &KPConvClassifier::classificationFailed,
                this, [this](const QString& msg) {
                    if (kpconvBtn_) kpconvBtn_->setEnabled(true);
                    updateStatus("  ⚠ AI classify: " + msg);
                });
        connect(kpconvClassifier_.get(), &KPConvClassifier::classificationProgress,
                this, [this](int done, int total, double eta) {
                    QString msg = QString("  ⏳ AI classify: tile %1/%2").arg(done).arg(total);
                    if (done < total && eta > 0.5) {
                        int secs = static_cast<int>(std::round(eta));
                        msg += (secs < 60)
                            ? QString(" — ETA %1 s").arg(secs)
                            : QString(" — ETA %1 min").arg(secs / 60);
                    }
                    updateStatus(msg);
                });
        if (kpconvBtn_) kpconvBtn_->setEnabled(true);
    }
#endif

    // Reset selection state
    lastSelection_ = {};
    if (hideBtn_)  hideBtn_->setEnabled(false);
    if (labelBtn_) labelBtn_->setEnabled(false);

    // Reset interaction mode
    if (lassoOverlay_) lassoOverlay_->setActive(false);
    if (lassoBtn_)     lassoBtn_->setChecked(false);

    // Fit view and render
    fitCamera();
    lodMgr_->updateScene();
    renderWin_->Render();

    setWindowTitle("OOC Viewer  —  " + QFileInfo(oocPath).fileName());
    updateStatus();
}
