#include "AlignDialog.h"
#include "ICloudSource.h"
#include "InteractorStyle.h"
#include "LodManager.h"
#include "ViewGizmo.h"

#include <QApplication>
#include <QButtonGroup>
#include <QCheckBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFontDatabase>
#include <QRegularExpression>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QKeyEvent>
#include <QLabel>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPainter>
#include <QPlainTextEdit>
#include <QPointer>
#include <QPushButton>
#include <QRadioButton>
#include <QScrollArea>
#include <QSpinBox>
#include <QSplitter>
#include <QStackedWidget>
#include <QTableWidget>
#include <QTimer>
#include <QVBoxLayout>
#include <QVTKOpenGLNativeWidget.h>
#include <QtConcurrent/QtConcurrent>

#include <vtkCallbackCommand.h>
#include <vtkCamera.h>
#include <vtkCommand.h>
#include <vtkGenericOpenGLRenderWindow.h>
#include <vtkPointPicker.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkRenderer.h>

#include <algorithm>
#include <cmath>

namespace {

const QColor kRefColour(80, 170, 255);    // reference cloud / its picks
const QColor kMovColour(255, 140, 40);    // imported cloud / its picks

std::array<std::array<uint8_t, 3>, 256> uniformPalette(const QColor& c)
{
    std::array<std::array<uint8_t, 3>, 256> p{};
    for (auto& e : p) e = { uint8_t(c.red()), uint8_t(c.green()), uint8_t(c.blue()) };
    return p;
}

QString fmtPoint(const Vec3d& p)
{
    return QString("%1, %2, %3").arg(p.x, 0, 'f', 3).arg(p.y, 0, 'f', 3).arg(p.z, 0, 'f', 3);
}

// Point budget per view manager: the window draws up to four clouds at once.
int64_t viewBudget()
{
    return std::clamp<int64_t>(LodManager::suggestStillBudget() / 3, 1'000'000, 4'000'000);
}

} // namespace

// ═════════════════════════════════════════════════════════════════════════════
//  AlignView
// ═════════════════════════════════════════════════════════════════════════════

// Numbered markers on top of the 3-D view, re-projected after every render.
class AlignView::MarkerLayer : public QWidget
{
public:
    MarkerLayer(AlignView* view, QWidget* parent) : QWidget(parent), view_(view)
    {
        setAttribute(Qt::WA_TransparentForMouseEvents);
        setAttribute(Qt::WA_NoSystemBackground);
        setAttribute(Qt::WA_TranslucentBackground);
    }

protected:
    void paintEvent(QPaintEvent*) override
    {
        if (view_->markers_.empty()) return;
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);
        const double dpr = devicePixelRatioF();
        const int* sz = view_->win_->GetSize();
        QFont f = p.font();
        f.setBold(true);
        p.setFont(f);
        for (const Marker& m : view_->markers_) {
            view_->ren_->SetWorldPoint(m.pos.x, m.pos.y, m.pos.z, 1.0);
            view_->ren_->WorldToDisplay();
            double d[3];
            view_->ren_->GetDisplayPoint(d);
            if (d[2] < 0.0 || d[2] > 1.0) continue;   // behind the camera
            const QPointF c(d[0] / dpr, (sz[1] - d[1]) / dpr);
            p.setPen(QPen(Qt::black, 3));
            p.drawEllipse(c, 6, 6);
            p.setPen(QPen(m.colour, 2));
            p.drawEllipse(c, 6, 6);
            p.drawLine(c + QPointF(-10, 0), c + QPointF(-4, 0));
            p.drawLine(c + QPointF(4, 0), c + QPointF(10, 0));
            p.drawLine(c + QPointF(0, -10), c + QPointF(0, -4));
            p.drawLine(c + QPointF(0, 4), c + QPointF(0, 10));
            const QPointF t = c + QPointF(9, -9);
            p.setPen(Qt::black);
            p.drawText(t + QPointF(1, 1), m.label);
            p.setPen(m.colour);
            p.drawText(t, m.label);
        }
    }

private:
    AlignView* view_;
};

AlignView::AlignView(const QString& title, QWidget* parent) : QWidget(parent)
{
    auto* lay = new QVBoxLayout(this);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->setSpacing(2);
    title_ = new QLabel(title, this);
    title_->setStyleSheet("QLabel { font-weight: bold; padding: 2px 4px; }");
    lay->addWidget(title_);

    vtk_ = new QVTKOpenGLNativeWidget(this);
    lay->addWidget(vtk_, 1);
    win_ = vtkSmartPointer<vtkGenericOpenGLRenderWindow>::New();
    vtk_->setRenderWindow(win_);
    ren_ = vtkSmartPointer<vtkRenderer>::New();
    ren_->SetBackground(0.12, 0.12, 0.14);
    win_->AddRenderer(ren_);

    style_ = vtkSmartPointer<PointCloudInteractorStyle>::New();
    style_->SetExternalRender(true);
    vtk_->interactor()->SetInteractorStyle(style_);

    layer_ = new MarkerLayer(this, vtk_);
    layer_->setGeometry(vtk_->rect());
    vtk_->installEventFilter(this);

    gizmo_ = new ViewGizmo(vtk_);
    placeViewGizmo();
    connect(gizmo_, &ViewGizmo::dragStarted, this, &AlignView::onInteracting);
    connect(gizmo_, &ViewGizmo::rotateRequested, this, &AlignView::rotateViewAbout);
    connect(gizmo_, &ViewGizmo::translateRequested, this, &AlignView::moveViewAlong);
    connect(gizmo_, &ViewGizmo::alignRequested, this, &AlignView::lookAlongAxis);
    connect(gizmo_, &ViewGizmo::dragFinished, this, &AlignView::onStill);

    still_ = new QTimer(this);
    still_->setSingleShot(true);
    still_->setInterval(200);
    connect(still_, &QTimer::timeout, this, &AlignView::onStill);

    auto onInteract = vtkSmartPointer<vtkCallbackCommand>::New();
    onInteract->SetClientData(this);
    onInteract->SetCallback([](vtkObject*, unsigned long, void* cd, void*) {
        static_cast<AlignView*>(cd)->onInteracting();
    });
    auto onEnd = vtkSmartPointer<vtkCallbackCommand>::New();
    onEnd->SetClientData(this);
    onEnd->SetCallback([](vtkObject*, unsigned long, void* cd, void*) {
        auto* v = static_cast<AlignView*>(cd);
        if (v->style_->InWheelGesture()) v->onInteracting(); else v->onStill();
    });
    vtk_->interactor()->AddObserver(vtkCommand::InteractionEvent, onInteract);
    vtk_->interactor()->AddObserver(vtkCommand::EndInteractionEvent, onEnd);

    // Markers follow every render, whoever triggered it (LOD batches included).
    auto onRender = vtkSmartPointer<vtkCallbackCommand>::New();
    onRender->SetClientData(this);
    onRender->SetCallback([](vtkObject*, unsigned long, void* cd, void*) {
        static_cast<AlignView*>(cd)->layer_->update();
    });
    ren_->AddObserver(vtkCommand::EndEvent, onRender);

    auto onCameraModified = vtkSmartPointer<vtkCallbackCommand>::New();
    onCameraModified->SetClientData(this);
    onCameraModified->SetCallback([](vtkObject*, unsigned long, void* cd, void*) {
        static_cast<AlignView*>(cd)->syncViewGizmo();
    });
    cameraObserverTag_ = ren_->GetActiveCamera()->AddObserver(vtkCommand::ModifiedEvent, onCameraModified);
    syncViewGizmo();
}

AlignView::~AlignView()
{
    if (cameraObserverTag_ && ren_)
        ren_->GetActiveCamera()->RemoveObserver(cameraObserverTag_);
    mgrs_.clear();   // their actors leave the renderer before it goes
}


LodManager* AlignView::addCloud(ICloudSource* cloud, int64_t budget)
{
    mgrs_.push_back(std::make_unique<LodManager>(cloud, ren_.Get(), this));
    mgrs_.back()->setStillBudget(budget);
    return mgrs_.back().get();
}

void AlignView::setSceneBounds(const double b[6])
{
    std::copy_n(b, 6, bounds_);
    for (auto& m : mgrs_) m->setSceneBounds(b);
}

void AlignView::fitCamera()
{
    const double c[3] = { (bounds_[0] + bounds_[1]) * 0.5, (bounds_[2] + bounds_[3]) * 0.5,
                          (bounds_[4] + bounds_[5]) * 0.5 };
    const double dx = bounds_[1] - bounds_[0], dy = bounds_[3] - bounds_[2], dz = bounds_[5] - bounds_[4];
    const double diag = std::max(1e-3, std::sqrt(dx * dx + dy * dy + dz * dz));
    vtkCamera* cam = ren_->GetActiveCamera();
    cam->SetFocalPoint(c);
    cam->SetPosition(c[0], c[1] - diag * 1.2, c[2] + diag * 0.6);
    cam->SetViewUp(0, 0, 1);
    ren_->ResetCameraClippingRange(bounds_);
    fitted_ = true;
}

void AlignView::refresh()
{
    if (!isVisible() || vtk_->width() <= 0) return;
    if (!fitted_) fitCamera();
    for (auto& m : mgrs_) { m->setInteracting(false); m->updateScene(); }
    win_->Render();
}

void AlignView::setMarkers(std::vector<Marker> m)
{
    markers_ = std::move(m);
    layer_->update();
}

void AlignView::onInteracting()
{
    for (auto& m : mgrs_) { m->setInteracting(true); m->updateScene(); }
    win_->Render();
    still_->start();
}

void AlignView::onStill()
{
    still_->stop();
    for (auto& m : mgrs_) { m->setInteracting(false); m->updateScene(); }
    win_->Render();
}

void AlignView::placeViewGizmo()
{
    if (!gizmo_ || !vtk_) return;
    constexpr int kMargin = 12;
    gizmo_->move(kMargin, std::max(0, vtk_->height() - gizmo_->height() - kMargin));
    gizmo_->raise();
}

void AlignView::syncViewGizmo()
{
    if (!gizmo_ || !ren_) return;
    auto* cam = ren_->GetActiveCamera();
    double pos[3], foc[3], up[3];
    cam->GetPosition(pos);
    cam->GetFocalPoint(foc);
    cam->GetViewUp(up);

    double d[3] = { pos[0] - foc[0], pos[1] - foc[1], pos[2] - foc[2] };
    const double dl = std::sqrt(d[0]*d[0] + d[1]*d[1] + d[2]*d[2]);
    if (dl < 1e-12) return;
    for (double& v : d) v /= dl;

    double r[3] = { up[1]*d[2] - up[2]*d[1], up[2]*d[0] - up[0]*d[2], up[0]*d[1] - up[1]*d[0] };
    const double rl = std::sqrt(r[0]*r[0] + r[1]*r[1] + r[2]*r[2]);
    if (rl < 1e-12) return;
    for (double& v : r) v /= rl;
    const double u[3] = { d[1]*r[2] - d[2]*r[1], d[2]*r[0] - d[0]*r[2], d[0]*r[1] - d[1]*r[0] };
    gizmo_->setView(r, u, d);
}

void AlignView::rotateViewAbout(int axis, double radians)
{
    if (axis < 0 || axis > 2) return;
    auto* cam = ren_->GetActiveCamera();
    double pos[3], foc[3], up[3];
    cam->GetPosition(pos);
    cam->GetFocalPoint(foc);
    cam->GetViewUp(up);

    const double phi = -radians, c = std::cos(phi), s = std::sin(phi);
    double k[3] = { 0, 0, 0 };
    k[axis] = 1;
    auto rotate = [&](const double v[3], double out[3]) {
        const double kxv[3] = { k[1]*v[2] - k[2]*v[1], k[2]*v[0] - k[0]*v[2], k[0]*v[1] - k[1]*v[0] };
        const double kv = k[0]*v[0] + k[1]*v[1] + k[2]*v[2];
        for (int i = 0; i < 3; ++i) out[i] = v[i]*c + kxv[i]*s + k[i]*kv*(1 - c);
    };
    const double rel[3] = { pos[0]-foc[0], pos[1]-foc[1], pos[2]-foc[2] };
    double relR[3], upR[3];
    rotate(rel, relR);
    rotate(up, upR);
    cam->SetPosition(foc[0] + relR[0], foc[1] + relR[1], foc[2] + relR[2]);
    cam->SetViewUp(upR);
    cam->OrthogonalizeViewUp();
    ren_->ResetCameraClippingRange();
    onInteracting();
}

void AlignView::moveViewAlong(int axis, double pixels)
{
    if (axis < 0 || axis > 2) return;
    auto* cam = ren_->GetActiveCamera();
    double pos[3], foc[3];
    cam->GetPosition(pos);
    cam->GetFocalPoint(foc);

    const double dx = pos[0]-foc[0], dy = pos[1]-foc[1], dz = pos[2]-foc[2];
    const double dist = std::sqrt(dx*dx + dy*dy + dz*dz);
    const double h = std::max(1, vtk_->height());
    const double wpp = 2.0 * dist * std::tan(cam->GetViewAngle() * 0.5
                                               * 3.14159265358979323846 / 180.0) / h;
    const double shift = -pixels * wpp;
    pos[axis] += shift;
    foc[axis] += shift;
    cam->SetPosition(pos);
    cam->SetFocalPoint(foc);
    ren_->ResetCameraClippingRange();
    onInteracting();
}

void AlignView::lookAlongAxis(int axis)
{
    if (axis < 0 || axis > 2) return;
    auto* cam = ren_->GetActiveCamera();
    double pos[3], foc[3];
    cam->GetPosition(pos);
    cam->GetFocalPoint(foc);
    const double dx = pos[0]-foc[0], dy = pos[1]-foc[1], dz = pos[2]-foc[2];
    const double dist = std::sqrt(dx*dx + dy*dy + dz*dz);

    double np[3] = { foc[0], foc[1], foc[2] };
    np[axis] += dist;
    cam->SetPosition(np);
    if (axis == 2) cam->SetViewUp(0, 1, 0); else cam->SetViewUp(0, 0, 1);
    cam->OrthogonalizeViewUp();
    ren_->ResetCameraClippingRange();
    onStill();
}

void AlignView::pickAt(const QPoint& pos)
{
    const double dpr = vtk_->devicePixelRatioF();
    const int* sz = win_->GetSize();
    const int x = int(std::lround(pos.x() * dpr));
    const int y = sz[1] - int(std::lround(pos.y() * dpr));
    vtkNew<vtkPointPicker> picker;
    picker->SetTolerance(0.006);
    if (!picker->Pick(x, y, 0, ren_)) return;
    const double* w = picker->GetPickPosition();
    emit picked(w[0], w[1], w[2]);
}

bool AlignView::eventFilter(QObject* o, QEvent* e)
{
    if (o == vtk_) {
        switch (e->type()) {
            case QEvent::Resize:
                layer_->setGeometry(vtk_->rect());
                placeViewGizmo();
                QTimer::singleShot(0, this, &AlignView::refresh);
                break;
            case QEvent::Show:
                QTimer::singleShot(0, this, &AlignView::refresh);
                break;
            case QEvent::MouseButtonPress: {
                auto* me = static_cast<QMouseEvent*>(e);
                if (me->button() == Qt::LeftButton) { pressAt_ = me->position().toPoint(); pressed_ = true; }
                break;
            }
            case QEvent::MouseButtonRelease: {
                auto* me = static_cast<QMouseEvent*>(e);
                if (me->button() == Qt::LeftButton && pressed_) {
                    pressed_ = false;
                    const QPoint d = me->position().toPoint() - pressAt_;
                    if (picking_ && d.manhattanLength() <= 4) {
                        const QPoint at = pressAt_;
                        // After the trackball has finished with this release.
                        QTimer::singleShot(0, this, [this, at] { pickAt(at); });
                    }
                }
                break;
            }
            default: break;
        }
    }
    return QWidget::eventFilter(o, e);
}

// ═════════════════════════════════════════════════════════════════════════════
//  AlignDialog
// ═════════════════════════════════════════════════════════════════════════════

AlignDialog::AlignDialog(ICloudSource* ref, const double refOrigin[3], const QString& refName,
                         std::unique_ptr<ICloudSource> moving, const double movOrigin[3],
                         const QString& movName, QWidget* parent)
    : QDialog(parent), ref_(ref), mov_(std::move(moving)), alive_(std::make_shared<std::atomic<bool>>(true))
{
    std::copy_n(refOrigin, 3, refO_);
    std::copy_n(movOrigin, 3, movO_);
    setWindowTitle(QString("Align %1 to %2").arg(movName, refName));
    resize(1500, 860);

    // Starting placement: data that already overlaps the cloud stays where it
    // is (it may be nearly registered); data elsewhere is brought next to it,
    // only so the overlay shows both — the pairs decide the real alignment.
    {
        double rLo[3], rHi[3], mLo[3], mHi[3];
        bool overlap = true;
        for (int a = 0; a < 3; ++a) {
            rLo[a] = ref_->globalBmin()[a] + refO_[a]; rHi[a] = ref_->globalBmax()[a] + refO_[a];
            mLo[a] = mov_->globalBmin()[a] + movO_[a]; mHi[a] = mov_->globalBmax()[a] + movO_[a];
            if (mHi[a] < rLo[a] || mLo[a] > rHi[a]) overlap = false;
        }
        if (!overlap)
            T0_ = Rigid3d::translation((rLo[0] + rHi[0] - mLo[0] - mHi[0]) * 0.5,
                                       (rLo[1] + rHi[1] - mLo[1] - mHi[1]) * 0.5,
                                       (rLo[2] + rHi[2] - mLo[2] - mHi[2]) * 0.5);
        T_ = T0_;
    }
    buildUi(refName, movName);
    connect(&fineWatch_, &QFutureWatcher<FineAlignResult>::finished, this, &AlignDialog::onFineFinished);
    updateColours();
    setTransform(T_, QString());
    updatePairs();

    // Test aid: OOC_ALIGN_SELFTEST=<prefix> runs pairs → overlay → G-ICP by
    // itself, saving <prefix>-1.png … after each step, then accepts.
    const QString self = qEnvironmentVariable("OOC_ALIGN_SELFTEST");
    if (!self.isEmpty()) {
        auto snap = [this, self](int k) { grab().save(QString("%1-%2.png").arg(self).arg(k)); };
        QTimer::singleShot(3000, this, [this, snap] { snap(1); onAlignPairs(); });
        QTimer::singleShot(6000, this, [this, snap] { snap(2); onRunFine(); });
        connect(&fineWatch_, &QFutureWatcher<FineAlignResult>::finished, this, [this, snap] {
            QTimer::singleShot(3000, this, [this, snap] { snap(3); accept(); });
        });
    }
}

AlignDialog::~AlignDialog()
{
    alive_->store(false);
    fineCancel_.store(true);
    fineWatch_.waitForFinished();
}

void AlignDialog::buildUi(const QString& refName, const QString& movName)
{
    auto* root = new QHBoxLayout(this);

    // ── Views ────────────────────────────────────────────────────────────────
    stack_ = new QStackedWidget(this);
    auto* split = new QSplitter(Qt::Horizontal, stack_);
    refView_ = new AlignView(QString("Reference — %1").arg(refName), split);
    movView_ = new AlignView(QString("To align — %1").arg(movName), split);
    split->addWidget(refView_);
    split->addWidget(movView_);
    stack_->addWidget(split);
    overView_ = new AlignView(QString("Overlay — reference (blue) and aligned data (orange)"), stack_);
    stack_->addWidget(overView_);
    root->addWidget(stack_, 1);

    const int64_t budget = viewBudget();
    refView_->addCloud(ref_, budget);
    movView_->addCloud(mov_.get(), budget);
    overRef_ = overView_->addCloud(ref_, budget);
    overMov_ = overView_->addCloud(mov_.get(), budget);
    {
        double b[6];
        for (int a = 0; a < 3; ++a) { b[2 * a] = ref_->globalBmin()[a]; b[2 * a + 1] = ref_->globalBmax()[a]; }
        refView_->setSceneBounds(b);
        for (int a = 0; a < 3; ++a) { b[2 * a] = mov_->globalBmin()[a]; b[2 * a + 1] = mov_->globalBmax()[a]; }
        movView_->setSceneBounds(b);
    }
    refView_->setPicking(true);
    movView_->setPicking(true);
    connect(refView_, &AlignView::picked, this, &AlignDialog::onRefPicked);
    connect(movView_, &AlignView::picked, this, &AlignDialog::onMovPicked);

    // ── Side panel ───────────────────────────────────────────────────────────
    auto* scroll = new QScrollArea(this);
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    scroll->setFixedWidth(450);
    auto* panel = new QWidget(scroll);
    scroll->setWidget(panel);
    auto* pl = new QVBoxLayout(panel);
    pl->setContentsMargins(4, 0, 8, 0);

    auto* modeBox = new QGroupBox("View", panel);
    auto* ml = new QHBoxLayout(modeBox);
    pairsMode_   = new QRadioButton("Point pairs", modeBox);
    overlayMode_ = new QRadioButton("Overlay", modeBox);
    trueColours_ = new QCheckBox("True colours", modeBox);
    trueColours_->setToolTip("Overlay: draw both clouds in their own colours instead of blue / orange");
    pairsMode_->setChecked(true);
    ml->addWidget(pairsMode_);
    ml->addWidget(overlayMode_);
    ml->addStretch(1);
    ml->addWidget(trueColours_);
    pl->addWidget(modeBox);
    connect(overlayMode_, &QRadioButton::toggled, this, [this](bool on) { setMode(on); });
    connect(trueColours_, &QCheckBox::toggled, this, [this] { updateColours(); overView_->refresh(); });

    // Coarse
    auto* coarseBox = new QGroupBox("1 · Coarse alignment — homologous points", panel);
    auto* cl = new QVBoxLayout(coarseBox);
    auto* help = new QLabel(
        "Click a point in the reference view, then the same point in the view of the data to "
        "align. Pick at least 3 pairs, well spread and not on one line; more pairs average out "
        "picking errors. Drag to rotate, right-drag or wheel to zoom.", coarseBox);
    help->setWordWrap(true);
    cl->addWidget(help);
    table_ = new QTableWidget(0, 4, coarseBox);
    table_->setHorizontalHeaderLabels({ "#", "Reference", "To align", "Residual" });
    table_->verticalHeader()->setVisible(false);
    table_->setSelectionBehavior(QAbstractItemView::SelectRows);
    table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
    table_->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
    table_->horizontalHeader()->setSectionResizeMode(2, QHeaderView::Stretch);
    table_->horizontalHeader()->setSectionResizeMode(3, QHeaderView::ResizeToContents);
    table_->setMinimumHeight(190);
    table_->verticalHeader()->setDefaultSectionSize(table_->fontMetrics().height() + 6);
    cl->addWidget(table_, 1);
    auto* tb = new QHBoxLayout;
    delBtn_   = new QPushButton("Delete pair", coarseBox);
    clearBtn_ = new QPushButton("Clear", coarseBox);
    coarseBtn_ = new QPushButton("Align from pairs", coarseBox);
    coarseBtn_->setDefault(false);
    loadBtn_ = new QPushButton("Load…", coarseBox);
    saveBtn_ = new QPushButton("Save…", coarseBox);
    loadBtn_->setToolTip("Read pairs from a text file: one pair per line, \"rx ry rz  mx my mz\" "
                         "(world coordinates: reference point, then the same point in the data to align)");
    saveBtn_->setToolTip("Write the complete pairs to a text file, in the same format");
    tb->addWidget(delBtn_);
    tb->addWidget(clearBtn_);
    tb->addStretch(1);
    tb->addWidget(loadBtn_);
    tb->addWidget(saveBtn_);
    cl->addLayout(tb);
    auto* tb2 = new QHBoxLayout;
    tb2->addStretch(1);
    tb2->addWidget(coarseBtn_);
    cl->addLayout(tb2);
    coarseInfo_ = new QLabel(coarseBox);
    coarseInfo_->setWordWrap(true);
    cl->addWidget(coarseInfo_);
    pl->addWidget(coarseBox);
    connect(delBtn_, &QPushButton::clicked, this, &AlignDialog::deleteSelectedPairs);
    connect(clearBtn_, &QPushButton::clicked, this, [this] { pairs_.clear(); updatePairs(); });
    connect(coarseBtn_, &QPushButton::clicked, this, &AlignDialog::onAlignPairs);
    connect(loadBtn_, &QPushButton::clicked, this, [this] {
        const QString f = QFileDialog::getOpenFileName(this, "Load point pairs", QString(), "Text (*.txt *.csv);;All files (*)");
        QString e;
        if (!f.isEmpty() && !loadPairs(f, &e)) QMessageBox::warning(this, "Load point pairs", e);
    });
    connect(saveBtn_, &QPushButton::clicked, this, [this] {
        const QString f = QFileDialog::getSaveFileName(this, "Save point pairs", "pairs.txt", "Text (*.txt)");
        QString e;
        if (!f.isEmpty() && !savePairs(f, &e)) QMessageBox::warning(this, "Save point pairs", e);
    });
    connect(table_, &QTableWidget::itemSelectionChanged, this, [this] {
        delBtn_->setEnabled(!table_->selectedItems().isEmpty());
    });

    // Fine
    auto* fineBox = new QGroupBox("2 · Fine alignment — Generalized-ICP", panel);
    auto* fl = new QFormLayout(fineBox);
    distSpin_ = new QDoubleSpinBox(fineBox);
    distSpin_->setRange(0.0, 1e5);
    distSpin_->setDecimals(3);
    distSpin_->setSingleStep(0.05);
    distSpin_->setSuffix(" m");
    distSpin_->setSpecialValueText("automatic");
    distSpin_->setValue(0.0);
    distSpin_->setToolTip("Largest distance between corresponding points in the first round; it is "
                          "halved round after round down to a few point spacings. Automatic: from "
                          "the coarse residual and the point spacing.");
    fl->addRow("Start distance", distSpin_);
    sampleSpin_ = new QSpinBox(fineBox);
    sampleSpin_->setRange(20, 5000);
    sampleSpin_->setSingleStep(50);
    sampleSpin_->setValue(300);
    sampleSpin_->setSuffix(" k points");
    sampleSpin_->setToolTip("Points of the data to align used in the overlap (the reference uses twice as many)");
    fl->addRow("Sample", sampleSpin_);
    auto* fb = new QHBoxLayout;
    fineBtn_ = new QPushButton("Run G-ICP", fineBox);
    cancelFineBtn_ = new QPushButton("Stop", fineBox);
    cancelFineBtn_->setEnabled(false);
    fb->addWidget(fineBtn_);
    fb->addWidget(cancelFineBtn_);
    fb->addStretch(1);
    fl->addRow(fb);
    fineInfo_ = new QLabel(fineBox);
    fineInfo_->setWordWrap(true);
    fl->addRow(fineInfo_);
    pl->addWidget(fineBox);
    connect(fineBtn_, &QPushButton::clicked, this, &AlignDialog::onRunFine);
    connect(cancelFineBtn_, &QPushButton::clicked, this, [this] { fineCancel_.store(true); });

    // Result
    auto* resBox = new QGroupBox("Alignment", panel);
    auto* rl = new QVBoxLayout(resBox);
    resultInfo_ = new QLabel(resBox);
    resultInfo_->setWordWrap(true);
    rl->addWidget(resultInfo_);
    matrixText_ = new QPlainTextEdit(resBox);
    matrixText_->setReadOnly(true);
    matrixText_->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
    matrixText_->setFixedHeight(82);
    matrixText_->setLineWrapMode(QPlainTextEdit::NoWrap);
    matrixText_->setToolTip("Row-major 4×4, data to align → reference, world coordinates");
    {
        QFont mf = matrixText_->font();
        mf.setPointSizeF(mf.pointSizeF() * 0.9);
        matrixText_->setFont(mf);
    }
    rl->addWidget(matrixText_);
    resetBtn_ = new QPushButton("Reset", resBox);
    auto* loadMatBtn = new QPushButton("Load matrix…", resBox);
    auto* saveMatBtn = new QPushButton("Save matrix…", resBox);
    loadMatBtn->setToolTip("Apply a matrix saved earlier (16 numbers, row-major, data to align → reference)");
    saveMatBtn->setToolTip("Save this matrix, to apply it again later (here, or with --append --transform-file)");
    auto* rb = new QHBoxLayout;
    rb->addWidget(loadMatBtn);
    rb->addWidget(saveMatBtn);
    rb->addStretch(1);
    rb->addWidget(resetBtn_);
    rl->addLayout(rb);
    pl->addWidget(resBox);
    connect(resetBtn_, &QPushButton::clicked, this, &AlignDialog::onReset);
    connect(loadMatBtn, &QPushButton::clicked, this, [this] {
        const QString f = QFileDialog::getOpenFileName(this, "Load alignment matrix", QString(), "Text (*.txt);;All files (*)");
        if (f.isEmpty()) return;
        QFile in(f);
        Rigid3d T;
        if (!in.open(QIODevice::ReadOnly) || !rigidFromText(in.readAll().toStdString(), T)) {
            QMessageBox::warning(this, "Load alignment matrix",
                QString("%1 does not hold a rigid transformation (16 numbers, row-major).").arg(QFileInfo(f).fileName()));
            return;
        }
        setTransform(T, QString("matrix from %1").arg(QFileInfo(f).fileName()));
    });
    connect(saveMatBtn, &QPushButton::clicked, this, [this] {
        const QString f = QFileDialog::getSaveFileName(this, "Save alignment matrix", "alignment.txt", "Text (*.txt)");
        if (f.isEmpty()) return;
        QFile out(f);
        if (!out.open(QIODevice::WriteOnly | QIODevice::Truncate) || out.write(rigidToText(T_).c_str()) < 0)
            QMessageBox::warning(this, "Save alignment matrix", QString("Cannot write %1").arg(f));
    });

    pl->addStretch(1);
    buttons_ = new QDialogButtonBox(QDialogButtonBox::Cancel, this);
    buttons_->addButton("Import aligned data", QDialogButtonBox::AcceptRole);
    connect(buttons_, &QDialogButtonBox::accepted, this, &AlignDialog::accept);
    connect(buttons_, &QDialogButtonBox::rejected, this, &AlignDialog::reject);

    auto* side = new QVBoxLayout;
    side->addWidget(scroll, 1);
    side->addWidget(buttons_);
    root->addLayout(side);
}

int AlignDialog::completePairs() const
{
    return int(std::count_if(pairs_.begin(), pairs_.end(), [](const Pair& p) { return p.hasRef && p.hasMov; }));
}

Vec3d AlignDialog::movCentreWorld() const
{
    return { (mov_->globalBmin()[0] + mov_->globalBmax()[0]) * 0.5 + movO_[0],
             (mov_->globalBmin()[1] + mov_->globalBmax()[1]) * 0.5 + movO_[1],
             (mov_->globalBmin()[2] + mov_->globalBmax()[2]) * 0.5 + movO_[2] };
}

void AlignDialog::onRefPicked(double x, double y, double z)
{
    const Vec3d w{ x + refO_[0], y + refO_[1], z + refO_[2] };
    auto it = std::find_if(pairs_.begin(), pairs_.end(), [](const Pair& p) { return !p.hasRef; });
    if (it == pairs_.end()) { pairs_.push_back({}); it = pairs_.end() - 1; }
    it->hasRef = true;
    it->ref = w;
    updatePairs();
}

void AlignDialog::onMovPicked(double x, double y, double z)
{
    const Vec3d w{ x + movO_[0], y + movO_[1], z + movO_[2] };
    auto it = std::find_if(pairs_.begin(), pairs_.end(), [](const Pair& p) { return !p.hasMov; });
    if (it == pairs_.end()) { pairs_.push_back({}); it = pairs_.end() - 1; }
    it->hasMov = true;
    it->mov = w;
    updatePairs();
}

bool AlignDialog::loadPairs(const QString& path, QString* error)
{
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly | QIODevice::Text)) {
        if (error) *error = QString("Cannot read %1").arg(path);
        return false;
    }
    std::vector<Pair> got;
    int lineNo = 0;
    for (const QString& line : QString::fromUtf8(f.readAll()).split('\n')) {
        ++lineNo;
        const QString l = line.section('#', 0, 0).trimmed();
        if (l.isEmpty()) continue;
        const QStringList t = l.split(QRegularExpression("[\\s,;]+"), Qt::SkipEmptyParts);
        double v[6];
        bool ok = t.size() == 6;
        for (int i = 0; ok && i < 6; ++i) v[i] = t[i].toDouble(&ok);
        if (!ok) {
            if (error) *error = QString("Line %1: expected six numbers (rx ry rz  mx my mz)").arg(lineNo);
            return false;
        }
        Pair p;
        p.hasRef = p.hasMov = true;
        p.ref = { v[0], v[1], v[2] };
        p.mov = { v[3], v[4], v[5] };
        got.push_back(p);
    }
    pairs_.insert(pairs_.end(), got.begin(), got.end());
    updatePairs();
    return true;
}

bool AlignDialog::savePairs(const QString& path, QString* error) const
{
    QFile f(path);
    if (!f.open(QIODevice::WriteOnly | QIODevice::Text)) {
        if (error) *error = QString("Cannot write %1").arg(path);
        return false;
    }
    QString s = "# reference x y z    data-to-align x y z   (world coordinates)\n";
    for (const Pair& p : pairs_)
        if (p.hasRef && p.hasMov)
            s += QString("%1 %2 %3  %4 %5 %6\n").arg(p.ref.x, 0, 'f', 4).arg(p.ref.y, 0, 'f', 4).arg(p.ref.z, 0, 'f', 4)
                     .arg(p.mov.x, 0, 'f', 4).arg(p.mov.y, 0, 'f', 4).arg(p.mov.z, 0, 'f', 4);
    f.write(s.toUtf8());
    return true;
}

void AlignDialog::deleteSelectedPairs()
{
    std::vector<int> rows;
    for (const QModelIndex& i : table_->selectionModel()->selectedRows()) rows.push_back(i.row());
    std::sort(rows.rbegin(), rows.rend());
    for (int r : rows)
        if (r >= 0 && r < int(pairs_.size())) pairs_.erase(pairs_.begin() + r);
    updatePairs();
}

void AlignDialog::keyPressEvent(QKeyEvent* e)
{
    if ((e->key() == Qt::Key_Delete || e->key() == Qt::Key_Backspace) && table_->hasFocus()) {
        deleteSelectedPairs();
        return;
    }
    // Enter must not import by accident while picking.
    if (e->key() == Qt::Key_Return || e->key() == Qt::Key_Enter) return;
    QDialog::keyPressEvent(e);
}

void AlignDialog::updatePairs()
{
    table_->setRowCount(int(pairs_.size()));
    std::vector<AlignView::Marker> refM, movM, overM;
    for (size_t i = 0; i < pairs_.size(); ++i) {
        const Pair& p = pairs_[i];
        const QString n = QString::number(i + 1);
        auto cell = [&](int col, const QString& s) {
            auto* it = new QTableWidgetItem(s);
            if (col == 0 || col == 3) it->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
            table_->setItem(int(i), col, it);
        };
        cell(0, n);
        cell(1, p.hasRef ? fmtPoint(p.ref) : QString("— click in the reference"));
        cell(2, p.hasMov ? fmtPoint(p.mov) : QString("— click in the data to align"));
        if (p.hasRef) table_->item(int(i), 1)->setToolTip(fmtPoint(p.ref));
        if (p.hasMov) table_->item(int(i), 2)->setToolTip(fmtPoint(p.mov));
        QString res;
        if (p.hasRef && p.hasMov && aligned_) {
            const Vec3d m = T_.apply(p.mov);
            res = QString::number(std::sqrt((m.x - p.ref.x) * (m.x - p.ref.x) + (m.y - p.ref.y) * (m.y - p.ref.y)
                                            + (m.z - p.ref.z) * (m.z - p.ref.z)), 'f', 3) + " m";
        }
        cell(3, res);
        if (p.hasRef) {
            const Vec3d l{ p.ref.x - refO_[0], p.ref.y - refO_[1], p.ref.z - refO_[2] };
            refM.push_back({ l, n, kRefColour });
            overM.push_back({ l, n, kRefColour });
        }
        if (p.hasMov) {
            movM.push_back({ { p.mov.x - movO_[0], p.mov.y - movO_[1], p.mov.z - movO_[2] }, n, kMovColour });
            const Vec3d m = T_.apply(p.mov);
            overM.push_back({ { m.x - refO_[0], m.y - refO_[1], m.z - refO_[2] }, n, kMovColour });
        }
    }
    refView_->setMarkers(refM);
    movView_->setMarkers(movM);
    overView_->setMarkers(overM);
    const int full = completePairs();
    const bool busy = fineWatch_.isRunning();
    coarseBtn_->setEnabled(full >= 3 && !busy);
    clearBtn_->setEnabled(!pairs_.empty() && !busy);
    saveBtn_->setEnabled(full > 0);
    delBtn_->setEnabled(!table_->selectedItems().isEmpty() && !busy);
    if (full < 3)
        coarseInfo_->setText(QString("%1 complete pair(s): %2 more needed.").arg(full).arg(3 - full));
    else if (!aligned_)
        coarseInfo_->setText(QString("%1 complete pairs: ready to align.").arg(full));
    table_->scrollToBottom();
}

void AlignDialog::onAlignPairs()
{
    std::vector<Vec3d> src, dst;
    for (const Pair& p : pairs_)
        if (p.hasRef && p.hasMov) { src.push_back(p.mov); dst.push_back(p.ref); }
    Rigid3d T;
    std::vector<double> resid;
    double rms = 0;
    if (!fitRigid(src, dst, T, &resid, &rms)) {
        QMessageBox::warning(this, "Coarse alignment",
            "The pairs do not determine a rotation: pick at least three points that are not on one line.");
        return;
    }
    coarseRms_ = rms;
    const auto worst = std::max_element(resid.begin(), resid.end());
    QString txt = QString("RMS of the pairs: %1 m over %2 pairs.").arg(rms, 0, 'f', 3).arg(src.size());
    if (src.size() >= 4 && *worst > 3.0 * rms && *worst > 0.05) {
        int n = 0, k = 0;
        for (const Pair& p : pairs_) {
            ++n;
            if (p.hasRef && p.hasMov && k++ == int(worst - resid.begin())) break;
        }
        txt += QString(" Pair %1 stands out (%2 m): check it.").arg(n).arg(*worst, 0, 'f', 3);
    }
    coarseInfo_->setText(txt);
    setTransform(T, QString("coarse alignment from %1 pairs (RMS %2 m)").arg(src.size()).arg(rms, 0, 'f', 3));
    if (!overlayMode_->isChecked()) overlayMode_->setChecked(true);
}

void AlignDialog::onRunFine()
{
    if (fineWatch_.isRunning()) return;
    FineAlignParams fp;
    fp.maxCorrDist = distSpin_->value();
    fp.coarseRms   = coarseRms_;
    fp.movSamples  = size_t(sampleSpin_->value()) * 1000;
    fp.refSamples  = fp.movSamples * 2;
    fineCancel_.store(false);
    setBusy(true);
    fineInfo_->setText("Sampling the overlap…");
    const Rigid3d init = T_;
    ICloudSource* ref = ref_;
    ICloudSource* mov = mov_.get();
    double ro[3], mo[3];
    std::copy_n(refO_, 3, ro);
    std::copy_n(movO_, 3, mo);
    QPointer<AlignDialog> self(this);
    auto alive = alive_;
    std::atomic<bool>* cancel = &fineCancel_;
    fineWatch_.setFuture(QtConcurrent::run([=]() {
        return fineAlign(*ref, ro, *mov, mo, init, fp,
            [=](int stage, int it, double rms, double fit) {
                if (alive->load())
                    QMetaObject::invokeMethod(qApp, [=] {
                        if (self)
                            self->fineInfo_->setText(QString("Round %1, iteration %2: RMS %3 m, overlap %4 %")
                                                         .arg(stage + 1).arg(it + 1).arg(rms, 0, 'f', 4)
                                                         .arg(fit * 100.0, 0, 'f', 1));
                    }, Qt::QueuedConnection);
                return !cancel->load();
            }, cancel);
    }));
}

void AlignDialog::onFineFinished()
{
    setBusy(false);
    const FineAlignResult r = fineWatch_.result();
    if (!r.ok) {
        fineInfo_->setText(QString("Not aligned: %1").arg(QString::fromStdString(r.error)));
        return;
    }
    const Rigid3d delta = r.worldT * T_.inverse();
    const Vec3d c = movCentreWorld();
    const Vec3d a = T_.apply(c), b = r.worldT.apply(c);
    const double shift = std::sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
    fineInfo_->setText(QString("%1 iterations%2 on %3 + %4 points. RMS %5 m within %6 m, overlap %7 %. "
                               "Correction: %8°, %9 m at the centre of the data.")
                           .arg(r.gicp.iterations).arg(r.gicp.converged ? " (converged)" : " (iteration limit)")
                           .arg(r.refPoints).arg(r.movPoints).arg(r.gicp.rms, 0, 'f', 4)
                           .arg(r.gicp.finalCorrDist, 0, 'f', 3).arg(r.gicp.fitness * 100.0, 0, 'f', 1)
                           .arg(delta.angleDeg(), 0, 'f', 4).arg(shift, 0, 'f', 3));
    setTransform(r.worldT, QString("G-ICP: RMS %1 m, overlap %2 %").arg(r.gicp.rms, 0, 'f', 4)
                               .arg(r.gicp.fitness * 100.0, 0, 'f', 1));
}

void AlignDialog::onReset()
{
    coarseRms_ = 0;
    aligned_ = false;
    coarseInfo_->clear();
    fineInfo_->clear();
    setTransform(T0_, QString());
    updatePairs();
}

void AlignDialog::setBusy(bool busy)
{
    fineBtn_->setEnabled(!busy);
    cancelFineBtn_->setEnabled(busy);
    resetBtn_->setEnabled(!busy);
    for (QAbstractButton* b : buttons_->buttons())
        if (buttons_->buttonRole(b) == QDialogButtonBox::AcceptRole) b->setEnabled(!busy);
    updatePairs();
}

void AlignDialog::setTransform(const Rigid3d& T, const QString& how)
{
    T_ = T;
    if (!how.isEmpty()) { aligned_ = true; summary_ = how; }
    const auto m = T_.toMatrix();
    QString s;
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j)
            s += j == 3 ? QString("%1").arg(m[4 * i + j], 16, 'f', 4)
                        : QString("%1").arg(m[4 * i + j], 12, 'f', 8);
        s += '\n';
    }
    matrixText_->setPlainText(s.trimmed());
    const Rigid3d rel = T_ * T0_.inverse();
    const Vec3d c = movCentreWorld();
    const Vec3d a = T0_.apply(c), b = T_.apply(c);
    const double shift = std::sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
    resultInfo_->setText(aligned_
        ? QString("%1.\nRotation %2°, the centre of the data moves by %3 m.")
              .arg(summary_).arg(T_.angleDeg(), 0, 'f', 4).arg(shift, 0, 'f', 3)
        : QString("Not aligned yet (rotation %1° from the data as stored).").arg(rel.angleDeg(), 0, 'f', 2));
    updateOverlay();
    updatePairs();
}

void AlignDialog::updateOverlay()
{
    // moving local → reference local
    const Rigid3d M = Rigid3d::translation(-refO_[0], -refO_[1], -refO_[2]) * T_
                    * Rigid3d::translation(movO_[0], movO_[1], movO_[2]);
    const auto m = M.toMatrix();
    overMov_->setModelMatrix(m.data());
    double lo[3], hi[3], mlo[3], mhi[3], b[6];
    for (int a = 0; a < 3; ++a) { lo[a] = mov_->globalBmin()[a]; hi[a] = mov_->globalBmax()[a]; }
    transformBox(M, lo, hi, mlo, mhi);
    for (int a = 0; a < 3; ++a) {
        b[2 * a]     = std::min<double>(ref_->globalBmin()[a], mlo[a]);
        b[2 * a + 1] = std::max<double>(ref_->globalBmax()[a], mhi[a]);
    }
    overView_->setSceneBounds(b);
    overView_->refresh();
}

void AlignDialog::updateColours()
{
    const bool real = trueColours_->isChecked();
    overRef_->setSourcePalette(uniformPalette(kRefColour));
    overMov_->setSourcePalette(uniformPalette(kMovColour));
    overRef_->setSourcePaletteAlways(true);
    overMov_->setSourcePaletteAlways(true);
    overRef_->setColorMode(real ? LodManager::ColorMode::Rgb : LodManager::ColorMode::Source);
    overMov_->setColorMode(real ? LodManager::ColorMode::Rgb : LodManager::ColorMode::Source);
}

void AlignDialog::setMode(bool overlay)
{
    stack_->setCurrentIndex(overlay ? 1 : 0);
    if (overlay) overView_->refresh();
    else { refView_->refresh(); movView_->refresh(); }
}

void AlignDialog::reject()
{
    fineCancel_.store(true);
    fineWatch_.waitForFinished();
    QDialog::reject();
}

void AlignDialog::accept()
{
    if (fineWatch_.isRunning()) return;
    if (!aligned_) {
        const auto b = QMessageBox::question(this, "Import aligned data",
            "No alignment has been computed: the data would be imported where it is "
            + QString(T0_.angleDeg() == 0 && T0_.translationNorm() == 0 ? "stored." : "shown (moved next to the cloud).")
            + "\n\nImport it anyway?");
        if (b != QMessageBox::Yes) return;
        if (summary_.isEmpty()) summary_ = "no alignment";
    }
    QDialog::accept();
}
