#include "MainWindow.h"
#include "AboutDialog.h"
#include "AlignDialog.h"
#include "SourceExport.h"
#include "SourceExportDialog.h"
#include <QStorageInfo>
#include "LodManager.h"
#include "CloudBenchmark.h"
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
#include <vtkFloatArray.h>
#include <vtkIdTypeArray.h>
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
#include <algorithm>
#include <QDoubleSpinBox>
#include <QSpinBox>
#include <QPushButton>
#include <QTimer>
#include <QStatusBar>
#include <QVBoxLayout>
#include <QWidget>
#include <QFileInfo>
#include <QEvent>
#include <QDialog>
#include <QDialogButtonBox>
#include <QPlainTextEdit>
#include <QFutureWatcher>
#include <QFontDatabase>
#include <QMouseEvent>
#include <QInputDialog>
#include <QColorDialog>
#include <QFormLayout>
#include <QMessageBox>
#include <QCheckBox>
#include <QComboBox>
#include <QFrame>
#include <cmath>
#include <cstring>
#include "CloudReader.h"
#include "RustImporter.h"
#include "CloudStats.h"
#include "CloudAnalysis.h"
#include <QLocale>
#include "FlowProgressDialog.h"
#include "CloudWriter.h"
#include "SourceCombo.h"
#include "ViewGizmo.h"

namespace {

// ── askOocBuildParams ───────────────────────────────────────────────────────
//   Asks for the three octree build parameters before an import. Returns false
//   if the user cancels (which cancels the import — see the call site).
//
//   The labels state what each parameter COSTS rather than what it is, because
//   the number alone tells the user nothing about which way to move it. The
//   same reasoning is why validateBuildParams()'s messages name consequences;
//   this dialog surfaces those messages verbatim on a bad combination instead
//   of silently clamping, so the user learns the constraint rather than having
//   their choice quietly overridden.
bool askOocBuildParams(QWidget* parent, OocBuildParams& params,
                       OocSourceInfo& src, int64_t estimatedPoints, bool existingOoc = false)
{
    QDialog dlg(parent);
    dlg.setWindowTitle("Import options");

    auto* internalSpin = new QSpinBox(&dlg);
    internalSpin->setRange(1, static_cast<int>(kInteractBudgetFloorPoints));
    internalSpin->setSingleStep(500);
    internalSpin->setValue(static_cast<int>(params.internalMax));
    internalSpin->setToolTip(
        "Points kept as the coarse sample at every internal node.\n\n"
        "Lower  → the builder's pre-allocated node table grows "
        "(≈640·N/value bytes), and the build can run out of RAM.\n"
        "Higher → the synchronous preload of the top 3 levels at startup gets "
        "heavier (≈73·value·16 bytes before the first frame).");

    auto* leafSpin = new QSpinBox(&dlg);
    leafSpin->setRange(1, 10'000'000);
    leafSpin->setSingleStep(5000);
    leafSpin->setValue(static_cast<int>(params.leafMax));
    leafSpin->setToolTip(
        "Point count above which a node is split further.\n\n"
        "Lower  → more nodes, so a larger NodeDesc array both on disk and in "
        "RAM, but finer LOD refinement steps.\n"
        "Higher → fewer, coarser nodes; above ~250 000 the finest level stops "
        "being reachable within the still-mode draw budget.\n\n"
        "Must be greater than the internal-node sample.");

    auto* levelSpin = new QSpinBox(&dlg);
    levelSpin->setRange(1, 24);
    levelSpin->setValue(static_cast<int>(params.maxLevel));
    levelSpin->setToolTip(
        "Hard depth cap, reached only where data is dense enough to keep "
        "splitting.\n\n"
        "Too low  → dense clusters end up in one oversized leaf that can never "
        "be refined.\n"
        "Too high → no benefit: past ~24 levels float32 node boxes can no "
        "longer separate distinct points.");

    auto* form = new QFormLayout;
    form->addRow("Internal-node sample:", internalSpin);
    form->addRow("Leaf capacity:",        leafSpin);
    form->addRow("Depth cap:",            levelSpin);

    auto* note = new QLabel(
        "These describe the octree being built and are stored in the .ooc "
        "file, so a cloud stays interpretable regardless of the defaults of "
        "whichever build opens it later.", &dlg);
    note->setWordWrap(true);
    note->setStyleSheet("color: gray;");

    // ── Fidelity: what this import will and will not carry across ────────────
    //
    //   Shown rather than assumed, because the answer depends on the source
    //   file and on how this binary was built. A user who converts a LAZ on a
    //   machine without laz-perf gets a viewable file that quietly cannot be
    //   exported; saying so at import time is the only moment where that is
    //   still actionable.
    auto* fidelity = new QLabel(&dlg);
    fidelity->setWordWrap(true);
    if (existingOoc) {
        fidelity->setText("Existing source records and any stored original point indices "
                          "will be retained. Original order cannot be recovered where "
                          "an input did not store it.");
    } else if (src.hasAttributes()) {
        QString what;
        switch (src.schema) {
            case OocAttrSchema::RawLas:
                what = QString("every LAS field (record format %1, %2 B/point) "
                               "plus the public header, VLRs and EVLRs")
                           .arg(src.lasPointFormat).arg(src.lasRecordLen);
                break;
            case OocAttrSchema::CanonicalE57: {
                QStringList f;
                for (uint32_t b = 0; b < E57F_Count; ++b)
                    if (src.canonFieldMask & (1u << b)) f << oocE57FieldName(b);
                what = QString("E57 fields [%1] (%2 B/point) plus scan headers, "
                               "poses, images and the source XML")
                           .arg(f.join(", ")).arg(src.attrStride);
                break;
            }
            case OocAttrSchema::Multi:
                what = QString("each file's own records (padded to %1 B/point) and "
                               "headers, plus which file every point came from")
                           .arg(src.attrStride);
                break;
            default: what = "per-point attributes"; break;
        }
        fidelity->setText("✔ Lossless import: " + what +
                          " will be stored and can be exported back"
                          + (src.schema == OocAttrSchema::Multi ? " (one source at a time)." : "."));
    } else {
        fidelity->setText(
            "⚠ Geometry and colour only. This source cannot be read losslessly "
            "by this build, so the resulting .ooc will not be exportable back "
            "to its original format.");
        fidelity->setStyleSheet("color: #a06000;");
    }

    // ── Source order ─────────────────────────────────────────────────────────
    auto* orderBox = new QCheckBox("Preserve original point order", &dlg);
    orderBox->setChecked(src.storeSourceIndex);
    orderBox->setEnabled(src.hasAttributes() && !existingOoc);
    if (existingOoc) orderBox->setText("Preserve existing source indices");
    orderBox->setToolTip(
        "Stores each point's index in the source file (8 bytes per point).\n\n"
        "On   → an export reproduces the original record order exactly, so the "
        "result can be byte-compared against the file it came from.\n"
        "Off  → values are still preserved in full; only the order of the "
        "records changes.\n\n"
        "Off by default: on a billion-point cloud this is 8 GB, and most "
        "consumers do not depend on record order.");

    auto* orderCost = new QLabel(&dlg);
    orderCost->setStyleSheet("color: gray;");
    auto updateCost = [&, orderCost, orderBox] {
        if (existingOoc || estimatedPoints <= 0 || !src.hasAttributes()) { orderCost->clear(); return; }
        const double gb = static_cast<double>(estimatedPoints) * 8.0 / (1024.0*1024.0*1024.0);
        orderCost->setText(orderBox->isChecked()
            ? QString("   adds ≈ %1 GB to this file").arg(gb, 0, 'f', 2)
            : QString("   would add ≈ %1 GB to this file").arg(gb, 0, 'f', 2));
    };
    QObject::connect(orderBox, &QCheckBox::toggled, &dlg, updateCost);
    updateCost();

    auto* buttons = new QDialogButtonBox(
        QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);

    auto* layout = new QVBoxLayout(&dlg);
    layout->addLayout(form);
    layout->addWidget(note);
    auto* sep = new QFrame(&dlg);
    sep->setFrameShape(QFrame::HLine);
    layout->addWidget(sep);
    layout->addWidget(fidelity);
    layout->addWidget(orderBox);
    layout->addWidget(orderCost);
    layout->addWidget(buttons);

    QObject::connect(buttons, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    QObject::connect(buttons, &QDialogButtonBox::accepted, &dlg, [&] {
        OocBuildParams candidate;
        candidate.internalMax = static_cast<uint32_t>(internalSpin->value());
        candidate.leafMax     = static_cast<uint32_t>(leafSpin->value());
        candidate.maxLevel    = static_cast<uint32_t>(levelSpin->value());

        QString why;
        if (!OocCloud::validateBuildParams(candidate, &why)) {
            QMessageBox::warning(&dlg, "Unusable combination", why);
            return;                       // keep the dialog open on the bad value
        }
        params = candidate;
        CloudReader::setStoreSourceIndex(src, orderBox->isChecked());
        dlg.accept();
    });

    return dlg.exec() == QDialog::Accepted;
}

} // namespace


// ── Constructor ───────────────────────────────────────────────────────────────

#ifdef HAVE_ONNXRUNTIME
#include <QCoreApplication>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QInputDialog>

// Asks for a KPConv model. A packaged macOS app carries its models inside the
// bundle, where a file panel does not lead: those are offered by name first.
// Empty result: cancelled.
static QString chooseKPConvModel(QWidget* parent, const QString& current)
{
    QString startDir = current.isEmpty() ? QDir::homePath() : QFileInfo(current).path();
#ifdef Q_OS_MACOS
    const QDir bundled(QCoreApplication::applicationDirPath() + "/../Resources/models");
    QStringList names = bundled.entryList({"*.onnx"}, QDir::Files, QDir::Name);
    if (!names.isEmpty()) {
        const QString other = "Other file…";
        const int selected = qMax(0, int(names.indexOf(QFileInfo(current).fileName())));
        names << other;
        bool ok = false;
        const QString name = QInputDialog::getItem(
            parent, "Select KPConv ONNX model", "Model:", names, selected, false, &ok);
        if (!ok) return {};
        if (name != other) return QDir::cleanPath(bundled.absoluteFilePath(name));
    }
#endif
    return QFileDialog::getOpenFileName(
        parent, "Select KPConv ONNX model", startDir,
        "ONNX model (*.onnx);;All files (*)");
}
#endif

MainWindow::MainWindow(const QString& oocPath, QWidget* parent)
    : QMainWindow(parent)
{
    // The window is intentionally initialized in this order:
    // 1) create VTK scene + data back-end,
    // 2) create UI controls bound to that back-end,
    // 3) trigger first camera fit + first LOD render.
    //
    // This prevents early UI callbacks from firing against null subsystems.
    setWindowTitle("PointSilva Studio  —  " + QFileInfo(oocPath).fileName());
    // setupVtk è il punto in cui il .ooc viene effettivamente aperto e la
    // nuvola di punti caricata (vedi cloud_->load più sotto): tutto il resto
    // (toolbar, menu, primo render) dipende dal fatto che cloud_ sia pronto.
    setupVtk(oocPath);
    setupToolbar();
#ifdef HAVE_ONNXRUNTIME
    setupKPConvPanel();
#endif
    setupMenuBar();
    // setupVtk() refreshed the "Color by" menu before it existed: do it again,
    // or the attribute entries (Source file included) stay hidden for the file
    // this window was opened with.
    refreshColorByMenu();

    // Debounce timer: when the camera stops moving, do a full-quality update.
    // Timer "single shot" riarmato ad ogni InteractionEvent (vedi cbInteract
    // in setupVtk): se non arriva un altro evento entro 120 ms la camera è
    // considerata ferma e scatta onCameraStill(), che passa il LodManager
    // dalla LOD "interattiva" (budget punti ridotto, SSE più permissivo,
    // per restare fluido durante drag/zoom) alla LOD "ferma" (piena qualità).
    stillTimer_ = new QTimer(this);
    stillTimer_->setSingleShot(true);
    stillTimer_->setInterval(120);   // ms
    connect(stillTimer_, &QTimer::timeout, this, &MainWindow::onCameraStill);

    // Initial render
    // Primo disegno della nuvola, eseguito una sola volta all'avvio:
    fitCamera();             // posiziona la camera per inquadrare l'intero bounding box della nuvola
    lodMgr_->updateScene();  // sceglie i nodi visibili per la camera appena impostata e ricostruisce l'actor
    renderWin_->Render();    // chiede a VTK/OpenGL di disegnare il frame sullo schermo
    updateStatus();          // aggiorna la status bar (es. conteggio punti/nodi visibili)
}

MainWindow::~MainWindow()
{
    // Same order as openCloud(): everything that runs work in the background
    // against cloud_ goes first, the pools are drained, and only then may the
    // members (cloud_ last) be destroyed. Left to the implicit member order,
    // a selection or classification still running when the window closes
    // would keep reading a cloud that no longer exists.
    // The camera observer points back at this window: it must go before it does.
    if (cameraObserverTag_ && renderer_)
        renderer_->GetActiveCamera()->RemoveObserver(cameraObserverTag_);
    cameraObserverTag_ = 0;
    viewGizmo_ = nullptr;
    lodMgr_.reset();          // waits for its own node loads
    lassoSel_.reset();
    planeSel_.reset();
    neighborSearch_.reset();
    noiseFilter_.reset();
    tressDetector_.reset();
#ifdef HAVE_ONNXRUNTIME
    kpconvClassifier_.reset();
#endif
    QThreadPool::globalInstance()->waitForDone();
    pointMask_.reset();       // waits for a sidecar write still in flight
}

// ── VTK setup ─────────────────────────────────────────────────────────────────

void MainWindow::setupVtk(const QString& oocPath)
{
    // ── Widget + render window ───────────────────────────────────────────────
    // Widget Qt che ospita la scena VTK; diventa il widget centrale della
    // finestra (occupa tutto lo spazio sotto toolbar/menu).
    vtkWidget_ = new QVTKOpenGLNativeWidget(this);
    setCentralWidget(vtkWidget_);

    // Render window VTK collegata al widget Qt: è la superficie su cui VTK
    // disegna effettivamente (OpenGL).
    renderWin_ = vtkSmartPointer<vtkGenericOpenGLRenderWindow>::New();
    vtkWidget_->setRenderWindow(renderWin_);

    // Renderer: contiene attori/camera per una singola vista 3D; qui se ne
    // usa uno solo, con sfondo grigio-blu scuro.
    renderer_ = vtkSmartPointer<vtkRenderer>::New();
    renderer_->SetBackground(0.12, 0.12, 0.14);
    renderWin_->AddRenderer(renderer_);

    // Ownership model:
    // - Qt owns vtkWidget_ as central widget.
    // - vtkWidget_ owns the underlying interactor lifecycle.
    // - vtkSmartPointer-owned VTK objects use ref-counting and are safe across
    //   callback registration as long as this MainWindow exists.

    // ── Custom interactor style (trackball) ──────────────────────────────────
    //   Lasso drawing is handled by the Qt overlay below, not by VTK events.
    // Stile di interazione custom (rotazione/pan/zoom "a trackball" attorno
    // alla nuvola) al posto di quello di default di VTK.
    style_ = vtkSmartPointer<PointCloudInteractorStyle>::New();
    // Every camera change is rendered by this window's own observers (below),
    // after the LOD has been re-picked for the new camera: the style's own
    // render would be a second, redundant draw of the whole cloud per event.
    style_->SetExternalRender(true);

    auto* iren = vtkWidget_->interactor();   // gestore eventi mouse/tastiera della render window
    iren->SetInteractorStyle(style_);

    // ── Lasso overlay (Qt) — sits on top of the VTK widget ───────────────────
    lassoOverlay_ = new LassoOverlay(vtkWidget_);
    lassoOverlay_->setGeometry(vtkWidget_->rect());
    lassoOverlay_->onLassoComplete = [this](const std::vector<QPoint>& pts,
                                             Qt::KeyboardModifiers mods) {
        onLassoDrawn(pts, mods);
    };
    vtkWidget_->installEventFilter(this);   // resize overlay with the widget

    // ── View gizmo (Qt overlay, bottom-left) ─────────────────────────────────
    //   Created after the lasso overlay so it sits above it; its round shape
    //   leaves the rest of the view to the trackball.
    viewGizmo_ = new ViewGizmo(vtkWidget_);
    placeViewGizmo();
    connect(viewGizmo_, &ViewGizmo::dragStarted, this, &MainWindow::onCameraInteractionStart);
    connect(viewGizmo_, &ViewGizmo::rotateRequested, this, [this](int axis, double rad) {
        rotateViewAbout(axis, rad);
    });
    connect(viewGizmo_, &ViewGizmo::translateRequested, this, [this](int axis, double px) {
        moveViewAlong(axis, px);
    });
    connect(viewGizmo_, &ViewGizmo::alignRequested, this, [this](int axis) {
        onCameraInteractionStart();
        lookAlongAxis(axis);
    });
    connect(viewGizmo_, &ViewGizmo::dragFinished, this, &MainWindow::onCameraStill);

    // Keep it drawn from the camera however the camera is moved (trackball,
    // wheel, "Previous view", fit…): one observer on the camera itself.
    {
        auto cb = vtkSmartPointer<vtkCallbackCommand>::New();
        cb->SetCallback([](vtkObject*, unsigned long, void* cd, void*) {
            reinterpret_cast<MainWindow*>(cd)->syncViewGizmo();
        });
        cb->SetClientData(this);
        cameraObserverTag_ = renderer_->GetActiveCamera()->AddObserver(vtkCommand::ModifiedEvent, cb);
        syncViewGizmo();
    }

    // Lasso overlay is a pure Qt layer in front of VTK:
    // - drawing and polygon acquisition are done in widget space,
    // - point querying still happens in OOC data space after coordinate
    //   conversion (see onLassoDrawn).

    // ── Bridge VTK interaction events to Qt slots ────────────────────────────
    //    vtkCallbackCommand carries a raw pointer to this MainWindow; safe
    //    because the observer is removed when iren is destroyed (which happens
    //    before ~MainWindow finishes).
    // Questo è il meccanismo che collega "la camera si sta muovendo" alla
    // scelta di livello di dettaglio (LOD) da mostrare: VTK non conosce Qt,
    // quindi si usa un vtkCallbackCommand "a basso livello" (funzione C con
    // client-data grezzo) invece di un Qt connect, e da lì si richiama il
    // relativo slot su MainWindow.
    auto cbInteract = vtkSmartPointer<vtkCallbackCommand>::New();
    cbInteract->SetCallback([](vtkObject*, unsigned long, void* cd, void*) {
        // Scatta ad OGNI variazione della camera durante il drag (rotazione,
        // pan, zoom): passa il LodManager in modalità "interacting" (budget
        // punti ridotto/SSE più permissivo) per restare fluido.
        reinterpret_cast<MainWindow*>(cd)->onCameraInteracting();
    });
    cbInteract->SetClientData(this);

    auto cbEnd = vtkSmartPointer<vtkCallbackCommand>::New();
    cbEnd->SetCallback([](vtkObject*, unsigned long, void* cd, void*) {
        // Scatta al rilascio del mouse (fine interazione): richiede subito
        // un render a piena qualità (lo stillTimer_ fa da rete di sicurezza
        // nel caso l'evento di fine interazione non arrivi).
        //
        // Per la rotella ogni singolo scatto è, per VTK, un'interazione
        // completa (Start → Dolly → End): trattarne la fine come "camera
        // ferma" ricostruirebbe la nuvola a piena qualità ad ogni scatto di
        // uno scroll. Uno scatto è invece un frame di un gesto in corso; a
        // piena qualità ci si arriva quando lo scroll si ferma (stillTimer_).
        auto* self = reinterpret_cast<MainWindow*>(cd);
        if (self->style_ && self->style_->InWheelGesture())
            self->onCameraInteracting();
        else
            self->onCameraStill();
    });
    cbEnd->SetClientData(this);

    auto cbStart = vtkSmartPointer<vtkCallbackCommand>::New();
    cbStart->SetCallback([](vtkObject*, unsigned long, void* cd, void*) {
        // Scatta all'inizio di ogni interazione (pressione del mouse, prima
        // che rotazione/pan/zoom la spostino): salva la camera com'era PRIMA
        // di quel gesto, così un colpo di mouse errato è reversibile col
        // pulsante "Previous view".
        reinterpret_cast<MainWindow*>(cd)->onCameraInteractionStart();
    });
    cbStart->SetClientData(this);

    // Registra i callback come osservatori degli eventi dell'interactor: da
    // qui in poi ogni movimento di camera aggiorna automaticamente cosa
    // viene disegnato e la cronologia di viste, senza bisogno di polling.
    iren->AddObserver(vtkCommand::StartInteractionEvent, cbStart);
    iren->AddObserver(vtkCommand::InteractionEvent, cbInteract);
    iren->AddObserver(vtkCommand::EndInteractionEvent, cbEnd);

    // Event bridge strategy:
    // InteractionEvent gives responsive coarse updates while the camera moves.
    // EndInteractionEvent and stillTimer_ converge to a full-quality refresh.

    // ── Point cloud logic ────────────────────────────────────────────────────
    cloudPath_ = oocPath;               // percorso salvato per usi successivi (es. sidecar .ooc1mask)
    // Questo è il vero e proprio "import" della nuvola in memoria:
    // openCloudSource sceglie il backend guardando il CONTENUTO del file
    // (.ooc → OocCloud, COPC/LAZ → CopcCloud) e ne legge l'indice dell'octree
    // — via mmap + tabella nodi per OOC1, via EVLR di gerarchia per COPC —
    // senza materializzare i punti (caricati on demand da LodManager tramite
    // loadNodeData). Se il file non è valido o non è leggibile, l'app termina
    // con un errore fatale: da qui in poi cloud_ è garantito essere valido e
    // utilizzabile da tutte le altre sottocomponenti (LodManager, selettori,
    // ecc.), che parlano solo con l'interfaccia ICloudSource.
    QString openErr;
    cloud_ = openCloudSource(oocPath, &openErr);
    if (!cloud_) {
        qFatal("Cannot load cloud %s: %s",
               qUtf8Printable(oocPath), qUtf8Printable(openErr));
    }
    qInfo() << "Backend:" << cloud_->backendName() << "—" << cloud_->formatDetails();

    // Da qui in poi la nuvola di punti è considerata "importata": tutto ciò
    // che segue costruisce le sottocomponenti (LOD, selezione, maschere,
    // classificatore AI) sopra a cloud_, già pronto.

    // ── LodManager: il vero motore della visualizzazione ────────────────────
    // È l'oggetto che decide, frame per frame, QUALI nodi dell'octree
    // disegnare e con che dettaglio, e che li fonde in un SINGOLO vtkActor
    // (una sola draw call) aggiunto a renderer_. Non carica mai l'intera
    // nuvola: parte dai livelli alti (grossolani) e li raffina solo dove
    // servono più dettagli (vedi selectCut/assignTakes in LodManager.cpp).
    // Da questo momento in poi tutto il rendering della nuvola passa da qui;
    // MainWindow si limita a dirgli "la camera è cambiata, aggiornati"
    // (vedi updateScene() più sotto e onCameraInteracting/onCameraStill).
    lodMgr_   = std::make_unique<LodManager>(cloud_.get(), renderer_, this);
    refreshColorByMenu();   // enable the attribute fields THIS file carries
    refreshSourcePanel();   // colour / visibility / lock of each merged source

    // Selettori di query (lazo/piano): NON disegnano nulla direttamente, ma
    // interrogano cloud_ in modo asincrono e producono un SelectionResult
    // (nodo -> indici locali dei punti che rientrano nella selezione). Il
    // rendering dell'evidenziazione avviene comunque tramite lodMgr_/actor
    // dedicati creati dagli slot collegati sotto.
    lassoSel_ = std::make_unique<LassoSelector>(cloud_.get(), this);
    planeSel_ = std::make_unique<PlaneSelector>(cloud_.get(), this);
    neighborSearch_ = std::make_unique<NeighborSearch>(cloud_.get(), this);

    // Core responsibilities of runtime subsystems:
    // - OocCloud: index metadata + node payload loading.
    // - LodManager: visible node selection + VTK actor updates.
    // - LassoSelector/PlaneSelector/NoiseFilter: asynchronous query engines
    //   producing SelectionResult (nodeIdx -> local point indices).
    // - NeighborSearch: K-nearest/radius query engine over the FULL octree,
    //   producing a NeighborResult (resolved point coordinates directly).

    // Quando una selezione asincrona finisce, gli slot sotto costruiscono la
    // geometria di evidenziazione (fuori da questo blocco) e forzano un
    // nuovo render: la selezione "si vede" solo dopo questo callback.
    connect(lassoSel_.get(), &LassoSelector::selectionComplete,
            this,            &MainWindow::onSelectionComplete);
    connect(planeSel_.get(), &PlaneSelector::selectionComplete,
            this,            &MainWindow::onPlaneSelectionComplete);
    connect(neighborSearch_.get(), &NeighborSearch::queryComplete,
            this,                 &MainWindow::onNeighborQueryComplete);

    // ── PointMask: punti nascosti dalla visualizzazione ──────────────────────
    // Bitmap persistente (un flag per punto) che marca i punti "nascosti"
    // dall'utente (bottone Hide). Viene inizializzata sulla forma di cloud_ e
    // ricaricata da un file sidecar accanto al .ooc, se presente.
    pointMask_ = std::make_unique<PointMask>();
    pointMask_->init(*cloud_);
    pointMask_->load(cloudPath_ + ".ooc1mask");
    // Collegando la maschera al LodManager, quest'ultimo la consulta ad ogni
    // rebuild dell'actor e scarta i punti mascherati PRIMA di caricarli in
    // VTK: nascondere punti non serve solo a livello grafico, riduce anche i
    // dati effettivamente inviati alla GPU.
    lodMgr_->setPointMask(pointMask_.get());

    // NoiseFilter: come i selettori, è un motore di query asincrono (rileva
    // outlier/rumore) che non disegna nulla di per sé; il risultato viene
    // poi trasformato in selezione/evidenziazione dallo slot collegato.
    noiseFilter_ = std::make_unique<NoiseFilter>(cloud_.get(), this);
    connect(noiseFilter_.get(), &NoiseFilter::detectionComplete,
            this,               &MainWindow::onNoiseDetectionComplete);

    // TressDetector: stesso schema di NoiseFilter, ma cerca specificamente le
    // "tresse" (gruppi di punti verticali allineati) lasciate da persone o
    // dall'operatore in movimento durante l'acquisizione mobile.
    tressDetector_ = std::make_unique<TressDetector>(cloud_.get(), this);
    connect(tressDetector_.get(), &TressDetector::detectionComplete,
            this,                 &MainWindow::onTressDetectionComplete);

#ifdef HAVE_ONNXRUNTIME
    // Classificatore AI (KPConv, opzionale, richiede ONNXRuntime a compile
    // time): assegna una classe semantica ai punti in background, tile per
    // tile. Anche qui: nessun disegno diretto, solo segnali di
    // avanzamento/completamento che aggiornano la status bar e (a
    // classificazione completata) i colori/etichette mostrati dal LodManager.
    kpconvClassifier_ = std::make_unique<KPConvClassifier>(cloud_.get(), this);
    kpconvClassifier_->setStatsPath(cloudPath_);
    connect(kpconvClassifier_.get(), &KPConvClassifier::classificationComplete,
            this, &MainWindow::onKPConvClassificationComplete);
    connect(kpconvClassifier_.get(), &KPConvClassifier::modelLoaded,
            this, &MainWindow::onKPConvModelLoaded);
    connect(kpconvClassifier_.get(), &KPConvClassifier::classificationFailed,
            this, [this](const QString& msg) {
                if (kpconvBtn_) kpconvBtn_->setEnabled(true);
                updateStatus("  ⚠ AI classify: " + msg);
            });
    connect(kpconvClassifier_.get(), &KPConvClassifier::classificationProgress,
            this, [this](int done, int total, double eta) {
                // Messaggio di avanzamento mostrato nella status bar, con ETA
                // stimata in secondi o minuti a seconda della durata residua.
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
    // Controls are split over three fixed rows (selection / view & analysis /
    // AI & display) so that nothing ends up in a toolbar's overflow menu on a
    // normal-width window.  The rows cannot be moved, floated or hidden from
    // the main window's context menu.
    auto newRow = [this](const QString& name, bool breakBefore) {
        if (breakBefore) addToolBarBreak();
        auto* t = addToolBar(name);
        t->setMovable(false);
        t->setFloatable(false);
        t->toggleViewAction()->setVisible(false);
        return t;
    };
    auto* tb = newRow("Selection", false);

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
    // The sidecar was loaded by setupVtk(), before this button existed.
    unhideAllBtn_->setEnabled(pointMask_ && !pointMask_->isEmpty());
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

    tb = newRow("View & analysis", true);

    // Undo the last camera move (rotate/pan/zoom). One history entry is
    // pushed at the START of every mouse-driven camera interaction (see
    // cbStart in setupVtk), so this restores the view exactly as it was
    // right before the most recent drag — the fix for an accidental/wrong
    // mouse gesture.
    prevViewBtn_ = new QPushButton("↩ Previous view");
    prevViewBtn_->setEnabled(false);
    prevViewBtn_->setToolTip(
        "Undo the last mouse-driven camera move (rotate/pan/zoom).\n"
        "Click repeatedly to step further back.");
    tb->addWidget(prevViewBtn_);
    connect(prevViewBtn_, &QPushButton::clicked, this, &MainWindow::onPreviousViewClicked);

    tb->addSeparator();

    // Target on-screen point spacing  (smaller = denser = more points drawn)
    tb->addWidget(new QLabel("  LOD detail: "));
    auto* spacingSlider = new QSlider(Qt::Horizontal);
    spacingSlider->setRange(1, 100);
    spacingSlider->setValue(50);      // default: ~2.7 px/pt (log scale) — slide left for detail
    spacingSlider->setFixedWidth(160);
    spacingSlider->setToolTip(
        "Target on-screen point spacing, 0.6-12 px per point (log scale).\n"
        "It sets how many points each node NEEDS to cover its footprint,\n"
        "which decides both how deep the octree is walked and how the point\n"
        "budget is shared out. Low = denser = more detail.");
    tb->addWidget(spacingSlider);
    connect(spacingSlider, &QSlider::valueChanged, this, &MainWindow::onSpacingChanged);
    onSpacingChanged(spacingSlider->value());

    // Max points (still view): how many points LodManager may draw once the
    // camera has settled. Defaults to a value LodManager derives from
    // currently available system RAM (see LodManager::suggestStillBudget()),
    // so a beefier machine gets more detail out of the box instead of the
    // same fixed cap everywhere.
    tb->addWidget(new QLabel("  Max pts: "));
    maxPtsSpin_ = new QSpinBox();
    // Range in thousands of points; must match LodManager's own clamp, or the
    // box would show a value the LOD engine silently refuses to honour.
    maxPtsSpin_->setRange(2000, 100000);     // 2M .. 100M
    maxPtsSpin_->setSingleStep(500);
    maxPtsSpin_->setSuffix(" k pts");
    maxPtsSpin_->setFixedWidth(110);
    maxPtsSpin_->setValue(static_cast<int>(lodMgr_->stillBudget() / 1000));
    maxPtsSpin_->setToolTip(QString(
        "Maximum points drawn once the camera stops moving (still-view LOD).\n"
        "Auto-sized at startup from available system RAM (currently ~%1 M pts\n"
        "suggested for this machine). Raise it for more detail if the machine\n"
        "keeps up; lower it if panning/zooming feels sluggish.")
        .arg(LodManager::suggestStillBudget() / 1'000'000.0, 0, 'f', 1));
    tb->addWidget(maxPtsSpin_);
    connect(maxPtsSpin_, QOverload<int>::of(&QSpinBox::valueChanged),
            this, &MainWindow::onMaxPointsChanged);

    tb->addSeparator();

    // Noise filter
    noiseBtn_ = new QPushButton("⚡ Noise…");
    noiseBtn_->setToolTip(
        "Detect sparse and blob-shaped points (noise / people ghosts).\n"
        "Pass 1: node density anomaly (no I/O).\n"
        "Pass 2: PCA blob classification per leaf node.");
    tb->addWidget(noiseBtn_);
    connect(noiseBtn_, &QPushButton::clicked, this, &MainWindow::onNoiseClicked);

    // Tress (braid) detector — point-and-click, like K-NN and AI classify.
    tressBtn_ = new QPushButton("🧵 Tresse");
    tressBtn_->setCheckable(true);
    tressBtn_->setToolTip(
        "Click near a suspected \"tress\": a near-vertical streak of stray points\n"
        "left by a person or the operator moving during a mobile-scanner scan.\n"
        "Everything within the radius is clustered (full out-of-core octree),\n"
        "then each cluster is tested in parallel for height, verticality,\n"
        "linearity and thickness.");
    tb->addWidget(tressBtn_);
    connect(tressBtn_, &QPushButton::toggled, this, &MainWindow::onTressToggled);

    tb->addWidget(new QLabel(" r:"));
    tressRadiusSpin_ = new QDoubleSpinBox();
    tressRadiusSpin_->setRange(0.5, 50.0);
    tressRadiusSpin_->setSingleStep(1.0);
    tressRadiusSpin_->setDecimals(1);
    tressRadiusSpin_->setValue(10.0);
    tressRadiusSpin_->setSuffix(" m");
    tressRadiusSpin_->setFixedWidth(80);
    tressRadiusSpin_->setToolTip("Radius of the sphere searched around the clicked point.");
    tb->addWidget(tressRadiusSpin_);

    tressParamsBtn_ = new QPushButton("⚙");
    tressParamsBtn_->setFixedWidth(32);
    tressParamsBtn_->setToolTip(
        "Tress detection thresholds.\n"
        "After each run the status bar reports how many clusters each criterion\n"
        "rejected — the biggest count is usually the knob to loosen.");
    tb->addWidget(tressParamsBtn_);
    connect(tressParamsBtn_, &QPushButton::clicked, this, &MainWindow::onTressParamsClicked);

    tb->addSeparator();

    // Neighbor search: K-nearest and radius queries against the FULL
    // out-of-core octree (every point ever written to the .ooc file, not just
    // the ones LodManager currently has loaded/visible).
    knnBtn_ = new QPushButton("◎ K-NN");
    knnBtn_->setCheckable(true);
    knnBtn_->setToolTip(
        "Click a point to find its K nearest neighbours across the FULL cloud\n"
        "(out-of-core best-first octree search — not limited to visible points).");
    tb->addWidget(knnBtn_);
    connect(knnBtn_, &QPushButton::toggled, this, &MainWindow::onKnnToggled);

    tb->addWidget(new QLabel(" k:"));
    knnKSpin_ = new QSpinBox();
    knnKSpin_->setRange(1, 100000);
    knnKSpin_->setValue(20);
    knnKSpin_->setFixedWidth(70);
    knnKSpin_->setToolTip("Number of nearest neighbours to return.");
    tb->addWidget(knnKSpin_);

    radiusBtn_ = new QPushButton("○ Radius");
    radiusBtn_->setCheckable(true);
    radiusBtn_->setToolTip(
        "Click a point to find all neighbours within a radius across the FULL\n"
        "cloud (out-of-core octree search with AABB pruning).");
    tb->addWidget(radiusBtn_);
    connect(radiusBtn_, &QPushButton::toggled, this, &MainWindow::onRadiusToggled);

    tb->addWidget(new QLabel(" r:"));
    radiusSpin_ = new QDoubleSpinBox();
    radiusSpin_->setRange(0.001, 1000.0);
    radiusSpin_->setSingleStep(0.1);
    radiusSpin_->setDecimals(3);
    radiusSpin_->setValue(1.0);
    radiusSpin_->setSuffix(" m");
    radiusSpin_->setFixedWidth(85);
    radiusSpin_->setToolTip("Search radius around the clicked point.");
    tb->addWidget(radiusSpin_);

    tb = newRow("AI & display", true);

#ifdef HAVE_ONNXRUNTIME
    // KPConv semantic classification
    kpconvBtn_ = new QPushButton("🤖 AI Classify…");
    kpconvBtn_->setCheckable(true);
    kpconvBtn_->setToolTip(
        "Click a point to semantically classify the surrounding sphere using KPConv\n"
        "(Paris-Lille-3D, 10 classes: ground, buildings, poles, cars, …).\n\n"
        "Results are shown per class. Pick a class in the dialog to\n"
        "make it the active selection for Hide / Label.");
    tb->addWidget(kpconvBtn_);
    connect(kpconvBtn_, &QPushButton::toggled, this, &MainWindow::onKPConvToggled);

    tb->addWidget(new QLabel(" r:"));
    kpconvRadiusSpin_ = new QDoubleSpinBox();
    kpconvRadiusSpin_->setRange(1.0, 50.0);
    kpconvRadiusSpin_->setSingleStep(1.0);
    kpconvRadiusSpin_->setDecimals(1);
    kpconvRadiusSpin_->setValue(10.0);
    kpconvRadiusSpin_->setSuffix(" m");
    kpconvRadiusSpin_->setFixedWidth(80);
    kpconvRadiusSpin_->setToolTip(
        "Radius of the sphere classified around the clicked point.\n"
        "Inference runs on overlapping tiles, so time grows with r³.");
    tb->addWidget(kpconvRadiusSpin_);

    // Input spacing: every point is binned into a voxel grid of this size and
    // each voxel reaches the model as the barycentre of its points, so clouds
    // from different scanners (density, noise, scan-line patterns) all arrive
    // at the same density.
    tb->addWidget(new QLabel(" Δ:"));
    kpconvSpacingSpin_ = new QDoubleSpinBox();
    kpconvSpacingSpin_->setRange(0.02, 1.00);
    kpconvSpacingSpin_->setSingleStep(0.02);
    kpconvSpacingSpin_->setDecimals(2);
    kpconvSpacingSpin_->setValue(0.10);
    kpconvSpacingSpin_->setSuffix(" m");
    kpconvSpacingSpin_->setFixedWidth(80);
    kpconvSpacingSpin_->setToolTip(
        "Point spacing of the input fed to KPConv.\n"
        "Points are grouped in cubes of this size; each cube becomes one input\n"
        "point at the average position of its points.  Every point of the cloud\n"
        "then takes the class of its cube.\n\n"
        "Increase it to reduce false detections on dense or noisy clouds whose\n"
        "characteristics differ from the training data (default 0.10 m).");
    tb->addWidget(kpconvSpacingSpin_);

    tb->addWidget(new QLabel(" tile:"));
    kpconvTileSpin_ = new QDoubleSpinBox();
    kpconvTileSpin_->setRange(1.0, 8.0);
    kpconvTileSpin_->setSingleStep(0.5);
    kpconvTileSpin_->setDecimals(1);
    kpconvTileSpin_->setValue(3.0);
    kpconvTileSpin_->setSuffix(" m");
    kpconvTileSpin_->setFixedWidth(75);
    kpconvTileSpin_->setToolTip(
        "Radius of each inference tile (the context the model sees at once).\n"
        "The model condenses every tile into 128 centres, so large tiles spread\n"
        "them thin (façades tend to become \"poles\") and small tiles lose context.\n"
        "Default 3 m, calibrated on an urban MLS cloud; time grows as tiles shrink.");
    tb->addWidget(kpconvTileSpin_);

    kpconvPanelBtn_ = new QPushButton("🗂 Classes");
    kpconvPanelBtn_->setCheckable(true);
    kpconvPanelBtn_->setToolTip(
        "Show the panel listing every AI classification run.\n"
        "Tick runs or single classes to show them together, untick to hide.");
    tb->addWidget(kpconvPanelBtn_);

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

    // Octree structure overlay
    octreeBoxBtn_ = new QPushButton("▦ Octree");
    octreeBoxBtn_->setCheckable(true);
    octreeBoxBtn_->setToolTip(
        "Draw the AABB of the octree nodes covering the current view.\n\n"
        "Each box is coloured by the fraction of the points available in that\n"
        "volume that are actually being displayed:\n"
        "  red     = nothing of that node is drawn (detail present on disk, not shown)\n"
        "  orange  → yellow = partial / coarse subsample\n"
        "  green   = full detail (leaf fully drawn)\n\n"
        "The status bar shows the same ratio for the whole view.");
    tb->addWidget(octreeBoxBtn_);
    connect(octreeBoxBtn_, &QPushButton::toggled,
            this, &MainWindow::onOctreeBoxesToggled);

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

    // Merged sources: id / colour / visibility / lock of each scan. Shown only
    // for a multi-source file — see refreshSourcePanel().
    sourceCombo_ = new SourceCombo;
    sourceComboAct_ = tb->addWidget(sourceCombo_);
    sourceComboAct_->setVisible(false);
    connect(sourceCombo_, &SourceCombo::colorByRequested, this, [this](bool on) {
        // Through the menu actions, so menu and panel can never disagree.
        if (on) {
            for (auto& e : colorByAttrActs_)
                if (e.field == AttrField::SourceFile && e.action->isEnabled()) { e.action->trigger(); return; }
        } else if (colorByRgbAct_) {
            colorByRgbAct_->trigger();
        }
    });
    // setupVtk() ran first and already built the state of the file given on
    // the command line, before this combo existed.
    if (sourceState_) {
        sourceCombo_->setState(sourceState_);
        sourceComboAct_->setVisible(true);
    }
}

// ── Camera event handlers ─────────────────────────────────────────────────────

void MainWindow::onCameraInteracting()
{
    if (!lodMgr_) return;
    // Interacting mode typically favors responsiveness over visual completeness:
    // LodManager may choose coarser nodes / fewer points while camera changes.
    lodMgr_->setInteracting(true);
    setHighlightInteractive(true);
    if (stillTimer_) stillTimer_->start();   // (re)start debounce
    lodMgr_->updateScene();
    renderWin_->Render();
    updateStatus();
}

void MainWindow::onCameraStill()
{
    if (!lodMgr_) return;
    if (stillTimer_) stillTimer_->stop();    // nothing left for the debounce to do
    // Still mode requests final quality for the current viewpoint.
    lodMgr_->setInteracting(false);
    setHighlightInteractive(false);
    lodMgr_->updateScene();
    renderWin_->Render();
    updateStatus();
}

// The selection highlight is a second actor drawn on top of the cloud. While
// the camera moves it is swapped for a thinned copy, for the same reason the
// cloud itself drops to the interactive budget: a highlight of several million
// points drawn at full size on every drag frame would by itself cost more than
// the whole LOD cloud does.
void MainWindow::setHighlightInteractive(bool interacting)
{
    if (!selActor_ || !selMapperFull_) return;
    vtkPolyDataMapper* want =
        (interacting && selMapperLite_) ? selMapperLite_.Get() : selMapperFull_.Get();
    if (selActor_->GetMapper() != want) selActor_->SetMapper(want);
}

// Cap on how many past views are kept — an undo trail, not an unbounded log.
static constexpr int kMaxViewHistory = 30;

// Wheel ticks closer together than this belong to the same scroll gesture.
static constexpr qint64 kWheelGestureGapMs = 400;

void MainWindow::onCameraInteractionStart()
{
    // Fires once per mouse-driven gesture (press → drag → release), right
    // before VTK moves the camera: exactly the granularity of "one mouse
    // stroke", so one click of prevViewBtn_ undoes one gesture.
    //
    // A scroll gesture is the exception: every wheel tick is an interaction
    // of its own, and one scroll would otherwise fill the whole trail with
    // views a few percent apart. Ticks arriving in quick succession count as
    // one gesture, saved once at its start.
    if (style_ && style_->InWheelGesture()) {
        const bool sameGesture = wheelClock_.isValid()
                              && wheelClock_.elapsed() < kWheelGestureGapMs;
        wheelClock_.start();
        if (sameGesture) return;
    }

    auto* cam = renderer_->GetActiveCamera();
    CameraState st;
    cam->GetPosition(st.pos);
    cam->GetFocalPoint(st.focal);
    cam->GetViewUp(st.viewUp);
    viewHistory_.push_back(st);
    if (viewHistory_.size() > kMaxViewHistory)
        viewHistory_.erase(viewHistory_.begin());

    if (prevViewBtn_) prevViewBtn_->setEnabled(true);
}

// ── View gizmo ───────────────────────────────────────────────────────────────

void MainWindow::placeViewGizmo()
{
    if (!viewGizmo_ || !vtkWidget_) return;
    constexpr int kMargin = 12;
    viewGizmo_->move(kMargin, std::max(0, vtkWidget_->height() - viewGizmo_->height() - kMargin));
    viewGizmo_->raise();
}

void MainWindow::syncViewGizmo()
{
    if (!viewGizmo_ || !renderer_) return;
    auto* cam = renderer_->GetActiveCamera();
    double pos[3], foc[3], up[3];
    cam->GetPosition(pos);
    cam->GetFocalPoint(foc);
    cam->GetViewUp(up);

    double d[3] = { pos[0] - foc[0], pos[1] - foc[1], pos[2] - foc[2] };   // scene → viewer
    const double dl = std::sqrt(d[0]*d[0] + d[1]*d[1] + d[2]*d[2]);
    if (dl < 1e-12) return;
    for (double& v : d) v /= dl;

    // right = up × toViewer, then up re-derived so the frame is orthonormal.
    double r[3] = { up[1]*d[2] - up[2]*d[1], up[2]*d[0] - up[0]*d[2], up[0]*d[1] - up[1]*d[0] };
    const double rl = std::sqrt(r[0]*r[0] + r[1]*r[1] + r[2]*r[2]);
    if (rl < 1e-12) return;
    for (double& v : r) v /= rl;
    const double u[3] = { d[1]*r[2] - d[2]*r[1], d[2]*r[0] - d[0]*r[2], d[0]*r[1] - d[1]*r[0] };

    viewGizmo_->setView(r, u, d);
}

void MainWindow::rotateViewAbout(int axis, double radians)
{
    if (axis < 0 || axis > 2 || !lodMgr_) return;
    auto* cam = renderer_->GetActiveCamera();
    double pos[3], foc[3], up[3];
    cam->GetPosition(pos);
    cam->GetFocalPoint(foc);
    cam->GetViewUp(up);

    // The scene turns by +radians about the axis, which is the camera turning
    // by -radians around the same axis through the focal point (Rodrigues).
    const double phi = -radians, c = std::cos(phi), s = std::sin(phi);
    double k[3] = { 0, 0, 0 }; k[axis] = 1;
    auto rot = [&](const double v[3], double out[3]) {
        const double kxv[3] = { k[1]*v[2] - k[2]*v[1], k[2]*v[0] - k[0]*v[2], k[0]*v[1] - k[1]*v[0] };
        const double kv = k[0]*v[0] + k[1]*v[1] + k[2]*v[2];
        for (int i = 0; i < 3; ++i) out[i] = v[i]*c + kxv[i]*s + k[i]*kv*(1 - c);
    };
    const double rel[3] = { pos[0]-foc[0], pos[1]-foc[1], pos[2]-foc[2] };
    double relR[3], upR[3];
    rot(rel, relR);
    rot(up, upR);
    cam->SetPosition(foc[0] + relR[0], foc[1] + relR[1], foc[2] + relR[2]);
    cam->SetViewUp(upR);
    cam->OrthogonalizeViewUp();
    renderer_->ResetCameraClippingRange();
    onCameraInteracting();
}

void MainWindow::moveViewAlong(int axis, double pixels)
{
    if (axis < 0 || axis > 2 || !lodMgr_) return;
    auto* cam = renderer_->GetActiveCamera();
    double pos[3], foc[3];
    cam->GetPosition(pos);
    cam->GetFocalPoint(foc);

    // World units per screen pixel at the focal distance.
    const double dist = std::sqrt((pos[0]-foc[0])*(pos[0]-foc[0]) + (pos[1]-foc[1])*(pos[1]-foc[1])
                                + (pos[2]-foc[2])*(pos[2]-foc[2]));
    const double h    = std::max(1, vtkWidget_->height());
    const double wpp  = 2.0 * dist * std::tan(cam->GetViewAngle() * 0.5 * 3.14159265358979323846 / 180.0) / h;

    // The scene follows the mouse, so the camera goes the other way.
    const double shift = -pixels * wpp;
    pos[axis] += shift;
    foc[axis] += shift;
    cam->SetPosition(pos);
    cam->SetFocalPoint(foc);
    renderer_->ResetCameraClippingRange();
    onCameraInteracting();
}

void MainWindow::lookAlongAxis(int axis)
{
    if (axis < 0 || axis > 2 || !lodMgr_) return;
    auto* cam = renderer_->GetActiveCamera();
    double pos[3], foc[3];
    cam->GetPosition(pos);
    cam->GetFocalPoint(foc);
    const double dist = std::sqrt((pos[0]-foc[0])*(pos[0]-foc[0]) + (pos[1]-foc[1])*(pos[1]-foc[1])
                                + (pos[2]-foc[2])*(pos[2]-foc[2]));

    double np[3] = { foc[0], foc[1], foc[2] };
    np[axis] += dist;
    cam->SetPosition(np);
    // Z up, except when looking along Z itself: then Y is up.
    if (axis == 2) cam->SetViewUp(0, 1, 0); else cam->SetViewUp(0, 0, 1);
    cam->OrthogonalizeViewUp();
    renderer_->ResetCameraClippingRange();
    onCameraStill();
}

void MainWindow::onPreviousViewClicked()
{
    if (viewHistory_.empty()) return;

    const CameraState st = viewHistory_.back();
    viewHistory_.pop_back();
    if (prevViewBtn_) prevViewBtn_->setEnabled(!viewHistory_.empty());

    auto* cam = renderer_->GetActiveCamera();
    cam->SetPosition(st.pos);
    cam->SetFocalPoint(st.focal);
    cam->SetViewUp(st.viewUp);
    renderer_->ResetCameraClippingRange();

    lodMgr_->updateScene();
    renderWin_->Render();
    updateStatus("  ↩ Previous view restored");
}

void MainWindow::onSpacingChanged(int val)
{
    // Map slider 1..100 → target point spacing 0.6..12 px/point, logarithmically.
    //
    // The spacing is what gives the LOD engine an ABSOLUTE notion of how many
    // points a node needs (projected area / spacing²), so the slider now moves
    // both ends of the pipeline: how deep the octree cut goes, and how many
    // points each node is granted out of the budget.
    //
    // 0.6 px is below one screen pixel per point (fully dense, budget-bound on
    // any real cloud); 12 px is a deliberately sparse preview. The old slider
    // was a screen-space-error threshold on a node's projected DIAMETER, which
    // said nothing about density and therefore had no visible effect over most
    // of its range on large clouds.
    static constexpr float kSpacingMin = 0.6f, kSpacingMax = 12.0f;
    curSpacingPx_ = kSpacingMin * std::pow(kSpacingMax / kSpacingMin, (val - 1) / 99.0f);
    if (lodMgr_) {
        lodMgr_->setTargetSpacingPx(curSpacingPx_);
        lodMgr_->updateScene();
        renderWin_->Render();
        updateStatus();
    }
}

void MainWindow::onMaxPointsChanged(int thousandsOfPoints)
{
    if (!lodMgr_) return;
    lodMgr_->setStillBudget(static_cast<int64_t>(thousandsOfPoints) * 1000);
    lodMgr_->updateScene();
    renderWin_->Render();
    updateStatus();
}

// ── Lasso interaction ─────────────────────────────────────────────────────────

void MainWindow::onDensityToggled(bool on)
{
    if (!cloud_ || !lodMgr_) return;

    if (on) {
        if (!densityMap_) {
            densityMap_ = std::make_unique<DensityMap>();
            const QString sidecar = cloudPath_ + ".dens";
            // A sidecar that does not match this cloud's node table (left over
            // from an earlier import under the same name) must not be used:
            // it is indexed by node.
            if (!densityMap_->load(sidecar)
                || densityMap_->nodeCount() != static_cast<size_t>(cloud_->nodeCount())) {
                // First activation computes density for the whole cloud and
                // persists it as sidecar; subsequent runs load instantly.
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

    // Keep the "Color by" menu's radio selection truthful whichever control
    // changed the mode — the toolbar button and the menu entry are two faces
    // of the same state. setChecked() alone does not re-emit triggered(), so
    // this cannot recurse back into onColorByTriggered().
    if (colorByDensityAct_) colorByDensityAct_->setChecked(on);
    if (!on && colorByRgbAct_) colorByRgbAct_->setChecked(true);

    lodMgr_->updateScene();
    renderWin_->Render();
}

// ── Octree structure overlay ─────────────────────────────────────────────────
// Mostra/nasconde le bounding box dei nodi dell'octree. L'overlay è ricostruito
// dal LodManager solo quando cambia l'insieme dei nodi disegnati, quindi
// accenderlo non ha costo per-frame; qui basta forzare un aggiornamento della
// scena e ridisegnare.
void MainWindow::onOctreeBoxesToggled(bool on)
{
    if (!lodMgr_) return;
    lodMgr_->setShowNodeBoxes(on);
    lodMgr_->updateScene();
    renderWin_->Render();
    updateStatus();
}

void MainWindow::onLassoToggled(bool on)
{
    lassoOverlay_->setActive(on);
    if (on && viewGizmo_) viewGizmo_->raise();   // stays usable while lassoing
    updateStatus(on ? QStringLiteral("  ✏ Draw lasso  (use ⊕/⊖ buttons or Shift/Alt to combine with existing selection)...") : QString());
}

// Resize the Qt overlay to track the VTK widget.
// Also intercepts left-click when planePicking_ is active so that the camera
// interactor does not start a rotation drag.
bool MainWindow::eventFilter(QObject* obj, QEvent* ev)
{
    if (obj == vtkWidget_ && ev->type() == QEvent::Resize) {
        if (lassoOverlay_) lassoOverlay_->setGeometry(vtkWidget_->rect());
        placeViewGizmo();
        // Il primo Resize "vero" (dimensione reale, non lo 0x0 visto dal
        // costruttore) è ciò che sblocca il guard in updateScene(): senza
        // questo, la vista resta quasi vuota finché non arriva un evento di
        // interazione (es. muovendo il mouse). Ricalcolare ad ogni resize
        // serve anche dopo: l'area proiettata dei nodi dipende dal viewport,
        // quindi ridimensionare la finestra cambia legittimamente il taglio.
        if (lodMgr_) {
            lodMgr_->updateScene();
            renderWin_->Render();
            updateStatus();
        }
    }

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

    if (obj == vtkWidget_ && tressPicking_
        && ev->type() == QEvent::MouseButtonPress) {
        auto* me = static_cast<QMouseEvent*>(ev);
        if (me->button() == Qt::LeftButton) {
            tressPicking_ = false;
            if (tressBtn_) tressBtn_->setChecked(false);
            onTressPick(me->position());
            return true;   // consume: prevents VTK camera drag
        }
    }

    if (obj == vtkWidget_ && (knnPicking_ || radiusPicking_)
        && ev->type() == QEvent::MouseButtonPress) {
        auto* me = static_cast<QMouseEvent*>(ev);
        if (me->button() == Qt::LeftButton) {
            const bool isKnn = knnPicking_;
            knnPicking_ = false;
            radiusPicking_ = false;
            if (knnBtn_)    knnBtn_->setChecked(false);
            if (radiusBtn_) radiusBtn_->setChecked(false);
            onNeighborPick(me->position(), isKnn);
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
            kpconvPending_ = {};
            kpconvPending_.cx         = static_cast<float>(wp[0]);
            kpconvPending_.cy         = static_cast<float>(wp[1]);
            kpconvPending_.cz         = static_cast<float>(wp[2]);
            kpconvPending_.radius     = static_cast<float>(kpconvRadiusSpin_->value());
            kpconvPending_.spacing    = static_cast<float>(kpconvSpacingSpin_->value());
            kpconvPending_.tileRadius = static_cast<float>(kpconvTileSpin_->value());
            kpconvClassifier_->startClassification(
                kpconvPending_.cx, kpconvPending_.cy, kpconvPending_.cz,
                kpconvPending_.radius, kpconvPending_.spacing,
                kpconvPending_.tileRadius);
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

    // Selection mode is captured now (at draw completion) so asynchronous work
    // later cannot be affected by UI state changes while selection runs.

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
        // VTK display coordinates use bottom-left origin; Qt widget points use
        // top-left origin. Horizontal axis is shared, vertical is flipped.
        poly.push_back({x, y});
    }

    const char* modeStr = (pendingLassoMode_ == SelectionMode::Add)      ? " [+add]"
                        : (pendingLassoMode_ == SelectionMode::Subtract)  ? " [-sub]"
                        : "";
    auto* cam = renderer_->GetActiveCamera();
    updateStatus(QString("  ⏳ Querying full cloud%1...").arg(modeStr));

    // startSelection runs against all indexed nodes, not just currently loaded
    // or visible points. This is the OOC-accurate behavior.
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

    // tol controls plane inlier thickness; conn controls graph-growth reach
    // between neighboring nodes/patches.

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
    restrictToVisible(result);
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

// ── Neighbor search (K-nearest / radius) ───────────────────────────────────────

void MainWindow::onKnnToggled(bool on)
{
    knnPicking_ = on;
    if (on) {
        radiusPicking_ = false;
        if (radiusBtn_) radiusBtn_->setChecked(false);
        if (lassoOverlay_) lassoOverlay_->setActive(false);
        if (lassoBtn_)     lassoBtn_->setChecked(false);
        updateStatus("  ◎ Click a point to find its K nearest neighbours...");
    } else {
        updateStatus();
    }
}

void MainWindow::onRadiusToggled(bool on)
{
    radiusPicking_ = on;
    if (on) {
        knnPicking_ = false;
        if (knnBtn_) knnBtn_->setChecked(false);
        if (lassoOverlay_) lassoOverlay_->setActive(false);
        if (lassoBtn_)     lassoBtn_->setChecked(false);
        updateStatus("  ○ Click a point to find neighbours within the radius...");
    } else {
        updateStatus();
    }
}

void MainWindow::onNeighborPick(QPointF pos, bool isKnn)
{
    if (neighborSearch_->isRunning()) {
        updateStatus("  ⚠ Neighbor search already running, please wait...");
        return;
    }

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
    const float x = static_cast<float>(wp[0]);
    const float y = static_cast<float>(wp[1]);
    const float z = static_cast<float>(wp[2]);

    // The click only resolves a screen position to a 3-D point (it must land
    // near currently-rendered geometry); the search that follows still walks
    // the FULL out-of-core octree, so results are not limited to visible or
    // already-loaded points.
    if (isKnn) {
        const int k = knnKSpin_->value();
        updateStatus(QString("  ⏳ Searching %1 nearest neighbours...").arg(k));
        neighborSearch_->findKNearest(x, y, z, k);
    } else {
        const float r = static_cast<float>(radiusSpin_->value());
        updateStatus(QString("  ⏳ Searching neighbours within %1 m...").arg(r));
        neighborSearch_->findInRadius(x, y, z, r);
    }
}

void MainWindow::onNeighborQueryComplete(NeighborResult result)
{
    highlightNeighbors(result);

    if (result.points.empty()) {
        updateStatus("  ◎ Neighbor search: no points found.");
        return;
    }

    const float dMin = result.distances.front();
    const float dMax = result.distances.back();
    updateStatus(
        QString("  ◎ Neighbor search: %1 pts  (dist %2 – %3 m)")
            .arg(result.points.size())
            .arg(static_cast<double>(dMin), 0, 'f', 3)
            .arg(static_cast<double>(dMax), 0, 'f', 3));
}

// Draws the query result directly from the resolved point coordinates —
// unlike highlightSelection() this does NOT depend on which octree nodes
// LodManager currently has cached, since NeighborSearch already read the
// matching points itself while walking the tree.

void MainWindow::highlightNeighbors(const NeighborResult& result)
{
    if (neighborActor_) {
        renderer_->RemoveActor(neighborActor_);
        neighborActor_ = nullptr;
    }
    if (result.points.empty()) {
        renderWin_->Render();
        return;
    }

    const vtkIdType n = static_cast<vtkIdType>(result.points.size());

    auto vtk_pts = vtkSmartPointer<vtkPoints>::New();
    vtk_pts->SetNumberOfPoints(n);

    auto cols = vtkSmartPointer<vtkUnsignedCharArray>::New();
    cols->SetNumberOfComponents(3);
    cols->SetName("Colors");
    cols->SetNumberOfTuples(n);

    const unsigned char kColor[3] = {0, 220, 255};   // cyan, distinct from yellow selection
    for (vtkIdType i = 0; i < n; ++i) {
        const Point3f& p = result.points[static_cast<size_t>(i)];
        vtk_pts->SetPoint(i, p.x, p.y, p.z);
        cols->SetTypedTuple(i, kColor);
    }

    auto conn = vtkSmartPointer<vtkIdTypeArray>::New();
    conn->SetNumberOfTuples(n);
    std::iota(conn->GetPointer(0), conn->GetPointer(0) + n, vtkIdType(0));

    auto offsets = vtkSmartPointer<vtkIdTypeArray>::New();
    offsets->SetNumberOfTuples(2);
    offsets->SetValue(0, 0);
    offsets->SetValue(1, n);

    auto verts = vtkSmartPointer<vtkCellArray>::New();
    verts->SetData(offsets, conn);

    auto poly = vtkSmartPointer<vtkPolyData>::New();
    poly->SetPoints(vtk_pts);
    poly->SetVerts(verts);
    poly->GetPointData()->SetScalars(cols);

    auto mapper = vtkSmartPointer<vtkPolyDataMapper>::New();
    mapper->SetInputData(poly);
    mapper->SetScalarVisibility(true);
    mapper->SetColorModeToDirectScalars();

    neighborActor_ = vtkSmartPointer<vtkActor>::New();
    neighborActor_->SetMapper(mapper);
    neighborActor_->GetProperty()->SetRepresentationToPoints();
    neighborActor_->GetProperty()->SetPointSize(6.0f);
    neighborActor_->GetProperty()->LightingOff();
    renderer_->AddActor(neighborActor_);
    renderWin_->Render();
}

// Per-node index lists are kept sorted and unique — every selector emits them
// that way (increasing point index) and both operations below preserve it —
// which is what lets union and difference be single linear merges. A list
// that arrives unsorted is normalised first rather than trusted.
static void ensureSortedUnique(std::vector<uint32_t>& v)
{
    if (std::is_sorted(v.begin(), v.end())
        && std::adjacent_find(v.begin(), v.end()) == v.end())
        return;
    std::sort(v.begin(), v.end());
    v.erase(std::unique(v.begin(), v.end()), v.end());
}

void MainWindow::mergeSelection(SelectionResult& base, const SelectionResult& add)
{
    // byNode maps nodeIdx -> sorted unique local point indices.
    // Merge is per-node union with deduplication.
    std::vector<uint32_t> merged, tmp;
    for (const auto& [nodeIdx, newIdxs] : add.byNode) {
        if (newIdxs.empty()) continue;
        auto& existing = base.byNode[nodeIdx];
        ensureSortedUnique(existing);

        const std::vector<uint32_t>* incoming = &newIdxs;
        if (!std::is_sorted(newIdxs.begin(), newIdxs.end())) {
            tmp = newIdxs;
            ensureSortedUnique(tmp);
            incoming = &tmp;
        }
        if (existing.empty()) { existing = *incoming; continue; }

        merged.clear();
        merged.reserve(existing.size() + incoming->size());
        std::set_union(existing.begin(), existing.end(),
                       incoming->begin(), incoming->end(),
                       std::back_inserter(merged));
        merged.erase(std::unique(merged.begin(), merged.end()), merged.end());
        existing.assign(merged.begin(), merged.end());
    }
    // totalSelected is recomputed from structural truth (vector sizes) to avoid
    // drift after add/subtract chains.
    base.totalSelected = 0;
    for (const auto& [_, v] : base.byNode) base.totalSelected += v.size();
}

void MainWindow::subtractSelection(SelectionResult& base, const SelectionResult& sub)
{
    // Subtraction is implemented as set difference per node.
    std::vector<uint32_t> kept, tmp;
    for (const auto& [nodeIdx, subIdxs] : sub.byNode) {
        auto it = base.byNode.find(nodeIdx);
        if (it == base.byNode.end()) continue;
        auto& existing = it->second;
        ensureSortedUnique(existing);

        const std::vector<uint32_t>* removing = &subIdxs;
        if (!std::is_sorted(subIdxs.begin(), subIdxs.end())) {
            tmp = subIdxs;
            std::sort(tmp.begin(), tmp.end());
            removing = &tmp;
        }

        kept.clear();
        kept.reserve(existing.size());
        std::set_difference(existing.begin(), existing.end(),
                            removing->begin(), removing->end(),
                            std::back_inserter(kept));
        if (kept.empty()) base.byNode.erase(it);
        else              existing.assign(kept.begin(), kept.end());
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
    restrictToVisible(result);   // sources that are off are not selectable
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
    struct NodeSel { const Point3f* pts; uint32_t count; const std::vector<uint32_t>* idxs; };
    std::vector<NodeSel> nodes;
    nodes.reserve(result.byNode.size());
    vtkIdType rawTotal = 0;
    for (auto& [nodeIdx, localIdxs] : result.byNode) {
        uint32_t cnt = 0;
        const Point3f* pts = lodMgr_->getNodeData(nodeIdx, cnt);
        if (!pts || localIdxs.empty()) continue;
        nodes.push_back({ pts, cnt, &localIdxs });
        rawTotal += static_cast<vtkIdType>(localIdxs.size());
    }

    // Nothing drawable: also REMOVE a highlight left over from the previous
    // selection, which would otherwise keep showing points that are no longer
    // selected (e.g. after a subtraction that emptied it).
    if (rawTotal == 0) {
        removeSelectionActor();
        renderWin_->Render();
        return;
    }

    // Builds the highlight geometry with at most `budget` points, each node
    // contributing in proportion to its share of the selection, spread evenly
    // over its selected points.
    //
    // Two-pass strategy:
    // pass 1 counts drawable points in currently cached nodes (after
    // decimation, if needed), pass 2 writes exact tuples into pre-sized VTK
    // arrays. This avoids repeated reallocation in VTK containers.
    auto build = [&](vtkIdType budget) -> vtkSmartPointer<vtkPolyDataMapper> {
        const bool decimate = rawTotal > budget && budget > 0;

        std::vector<size_t> takes(nodes.size());
        vtkIdType total = 0;
        for (size_t ni = 0; ni < nodes.size(); ++ni) {
            const size_t n = nodes[ni].idxs->size();
            takes[ni] = decimate
                ? std::max<size_t>(1, static_cast<size_t>(
                      (static_cast<double>(n) * static_cast<double>(budget))
                      / static_cast<double>(rawTotal)))
                : n;
            total += static_cast<vtkIdType>(takes[ni]);
        }

        auto coords = vtkSmartPointer<vtkFloatArray>::New();
        coords->SetNumberOfComponents(3);
        coords->SetNumberOfTuples(total);
        float* cp = coords->GetPointer(0);

        for (size_t ni = 0; ni < nodes.size(); ++ni) {
            const NodeSel& ns = nodes[ni];
            const std::vector<uint32_t>& idxs = *ns.idxs;
            const size_t n = idxs.size(), take = takes[ni];
            for (size_t i = 0; i < take; ++i) {
                const uint32_t li = decimate ? idxs[(i * n) / take] : idxs[i];
                // A selection index past the node's payload cannot be drawn
                // (and must not be read): repeat the node's first point.
                const Point3f& p = ns.pts[li < ns.count ? li : 0];
                *cp++ = p.x; *cp++ = p.y; *cp++ = p.z;
            }
        }

        auto vtk_pts = vtkSmartPointer<vtkPoints>::New();
        vtk_pts->SetData(coords);

        // Single poly-vertex cell (same approach as main cloud actor)
        // VTK poly-vertex encoding:
        // - offsets = [0, k] means one cell spanning k point ids.
        // - conn stores the k point ids [0..k-1].
        // This is compact and efficient for pure point rendering.
        auto conn = vtkSmartPointer<vtkIdTypeArray>::New();
        conn->SetNumberOfTuples(total);
        std::iota(conn->GetPointer(0), conn->GetPointer(0) + total, vtkIdType(0));

        auto offsets = vtkSmartPointer<vtkIdTypeArray>::New();
        offsets->SetNumberOfTuples(2);
        offsets->SetValue(0, 0);
        offsets->SetValue(1, total);

        auto verts = vtkSmartPointer<vtkCellArray>::New();
        verts->SetData(offsets, conn);

        auto poly = vtkSmartPointer<vtkPolyData>::New();
        poly->SetPoints(vtk_pts);
        poly->SetVerts(verts);

        // One colour for the whole actor: no per-point colour array to build,
        // upload or keep.
        auto mapper = vtkSmartPointer<vtkPolyDataMapper>::New();
        mapper->SetInputData(poly);
        mapper->SetScalarVisibility(false);
        return mapper;
    };

    // Cap the highlight actor to the same point budget the main LOD cloud
    // respects (lodMgr_->stillBudget()). Without this, a selection spanning
    // many/large cached nodes (e.g. a whole plane, or a noise/AI-classify
    // pass over the full cloud) draws EVERY selected point every frame,
    // uncapped and unscaled by distance/screen size — unlike the main cloud,
    // whose point count is always kept within budget. That made the view
    // look "full detail" everywhere and made rendering unacceptably heavy
    // once a large selection existed.
    //
    // While the camera moves the cap drops to the interactive budget, exactly
    // as it does for the cloud (see setHighlightInteractive): the thinned copy
    // is built here once, only when the selection is larger than that budget.
    const vtkIdType stillBudget    = static_cast<vtkIdType>(lodMgr_->stillBudget());
    const vtkIdType interactBudget = static_cast<vtkIdType>(lodMgr_->interactBudget());
    selMapperFull_ = build(stillBudget);
    selMapperLite_ = (rawTotal > interactBudget && interactBudget > 0)
        ? build(interactBudget) : nullptr;

    if (!selActor_) {
        selActor_ = vtkSmartPointer<vtkActor>::New();
        renderer_->AddActor(selActor_);
    }
    selActor_->GetProperty()->SetRepresentationToPoints();
    selActor_->GetProperty()->SetPointSize(4.0f);
    selActor_->GetProperty()->LightingOff();
    selActor_->GetProperty()->SetColor(hr / 255.0, hg / 255.0, hb / 255.0);
    selActor_->SetMapper(selMapperFull_);
    setHighlightInteractive(lodMgr_->interacting());
    renderWin_->Render();
}

void MainWindow::removeSelectionActor()
{
    if (selActor_) {
        renderer_->RemoveActor(selActor_);
        selActor_ = nullptr;
    }
    selMapperFull_ = nullptr;
    selMapperLite_ = nullptr;
}

void MainWindow::clearHighlight()
{
    const bool hadAny = selActor_ || neighborActor_;
    removeSelectionActor();
    if (neighborActor_) {
        renderer_->RemoveActor(neighborActor_);
        neighborActor_ = nullptr;
    }
    if (hadAny) renderWin_->Render();
    updateStatus();
}

// ── Status bar ────────────────────────────────────────────────────────────────

// Formatta un conteggio di punti in forma compatta (1.2M / 340k / 512).
static QString fmtPoints(int64_t n)
{
    if (n >= 1'000'000) return QString::number(n / 1.0e6, 'f', 1) + "M";
    if (n >= 1'000)     return QString::number(n / 1000)          + "k";
    return QString::number(n);
}

// Colore HTML preso dalla STESSA rampa usata per le bounding box, così il
// riassunto testuale e le scatole in vista parlano la stessa lingua.
static QString ratioHtmlColor(float ratio)
{
    unsigned char c[3];
    LodManager::ratioColor(ratio, c);
    return QString("#%1%2%3")
        .arg(c[0], 2, 16, QLatin1Char('0'))
        .arg(c[1], 2, 16, QLatin1Char('0'))
        .arg(c[2], 2, 16, QLatin1Char('0'));
}

void MainWindow::updateStatus(const QString& extra)
{
    if (!statusLabel_) return;
    if (!extra.isEmpty()) {
        statusLabel_->setTextFormat(Qt::PlainText);
        statusLabel_->setText(extra);
        return;
    }

    if (lodMgr_) {
        int nodes = lodMgr_->visibleNodes();
        int pts   = lodMgr_->visiblePoints();
        QString base = QString("  Nodes visible: %1 | Points: %2k | Spacing: %3 px/pt")
                           .arg(nodes)
                           .arg(pts / 1000)
                           .arg(static_cast<double>(curSpacingPx_), 0, 'f', 1);

        if (!lodMgr_->showNodeBoxes()) {
            statusLabel_->setTextFormat(Qt::PlainText);
            statusLabel_->setText(base);
            return;
        }

        // ── Riassunto dell'overlay octree, colorato con la rampa del rapporto ──
        // Il colore della percentuale è lo stesso che avrebbe una bounding box
        // con quel rapporto: verde = si sta vedendo (quasi) tutto il dettaglio
        // disponibile in vista, rosso = se ne sta vedendo una frazione minima.
        const auto& bs = lodMgr_->boxStats();
        const QString col = ratioHtmlColor(bs.ratio);

        QString html = "&nbsp;&nbsp;" + base.trimmed().toHtmlEscaped();
        html += QString(
                    " | <b>Octree:</b> %1 box (lvl %2–%3) | "
                    "<span style='color:%4;'><b>%5 / %6 pts = %7%</b></span>"
                    " | <span style='color:#ff2828;'>%8 empty</span>")
                    .arg(bs.boxes)
                    .arg(bs.minLevel)
                    .arg(bs.maxLevel)
                    .arg(col)
                    .arg(fmtPoints(bs.shownPoints))
                    .arg(fmtPoints(bs.availPoints))
                    .arg(static_cast<double>(bs.ratio) * 100.0, 0, 'f',
                         bs.ratio < 0.01f ? 2 : 1)
                    .arg(bs.emptyNodes);

        statusLabel_->setTextFormat(Qt::RichText);
        statusLabel_->setText(html);
    }
}

// ═════════════════════════════════════════════════════════════════════════════
// Mask actions
// ═════════════════════════════════════════════════════════════════════════════

void MainWindow::saveMask()
{
    if (!pointMask_ || !lodMgr_) return;
    // Persist the sidecar, then notify the LOD manager so visible actors can be
    // re-colored/hidden according to updated mask flags. The write happens in
    // the background from a snapshot of the mask as it is now: on a cloud with
    // many classified points the sidecar is hundreds of MB, and rewriting it
    // on this thread froze the UI after every Hide/Label.
    pointMask_->saveAsync(cloudPath_ + ".ooc1mask");
    if (unhideAllBtn_) unhideAllBtn_->setEnabled(!pointMask_->isEmpty());
    lodMgr_->maskChanged();
    lodMgr_->updateScene();
    renderWin_->Render();
}

void MainWindow::onHideSelection()
{
    if (!pointMask_ || lastSelection_.byNode.empty()) return;
    const uint64_t locked = skipLocked(lastSelection_);
    if (lastSelection_.byNode.empty()) {
        clearHighlight();
        if (hideBtn_)  hideBtn_->setEnabled(false);
        if (labelBtn_) labelBtn_->setEnabled(false);
        updateStatus(QString("  🔒 Nothing hidden: all %1 selected pts belong to locked sources.").arg(locked));
        return;
    }
    pointMask_->applyFlags(lastSelection_, kFlagHidden);
    clearHighlight();
    lastSelection_ = {};
    if (hideBtn_)  hideBtn_->setEnabled(false);
    if (labelBtn_) labelBtn_->setEnabled(false);
    saveMask();
    updateStatus(locked ? QString("  👁 Points hidden and saved to sidecar (%1 pts of locked sources left untouched).").arg(locked)
                        : QString("  👁 Points hidden and saved to sidecar."));
}

void MainWindow::onLabelSelection()
{
    if (!pointMask_ || lastSelection_.byNode.empty()) return;

    // Ask for label name
    bool ok = false;
    QString name = QInputDialog::getText(this, "Label name",
                                         "Name for this surface\n"
                                         "(an existing name adds the points to that label):",
                                         QLineEdit::Normal, {}, &ok);
    name = name.trimmed();
    if (!ok || name.isEmpty()) return;

    const uint64_t locked = skipLocked(lastSelection_);
    if (lastSelection_.byNode.empty()) {
        clearHighlight();
        if (hideBtn_)  hideBtn_->setEnabled(false);
        if (labelBtn_) labelBtn_->setEnabled(false);
        updateStatus(QString("  🔒 Nothing labelled: all %1 selected pts belong to locked sources.").arg(locked));
        return;
    }

    // A name already in use means "more points of that same class": reuse its
    // slot and colour. Without this every Label click consumed one of the 64
    // slots, so a classification built up in several strokes ran out of them.
    int  labelId  = pointMask_->findLabel(name);
    bool existing = labelId >= 0;
    if (!existing) {
        labelId = pointMask_->nextFreeLabel();
        if (labelId < 0) {
            updateStatus("  ⚠ All 64 label slots are full.");
            return;
        }

        // Ask for label colour
        QColor col = QColorDialog::getColor(
            QColor(pointMask_->label(labelId).r,
                   pointMask_->label(labelId).g,
                   pointMask_->label(labelId).b),
            this, "Label colour");
        if (!col.isValid()) return;

        // Write label definition
        LabelDef& ld = pointMask_->label(labelId);
        QByteArray nameBytes = name.toUtf8();
        std::strncpy(ld.name, nameBytes.constData(), sizeof(ld.name) - 1);
        ld.name[sizeof(ld.name) - 1] = '\0';
        ld.r = static_cast<uint8_t>(col.red());
        ld.g = static_cast<uint8_t>(col.green());
        ld.b = static_cast<uint8_t>(col.blue());
    }

    const uint64_t labelled = lastSelection_.totalSelected;   // before it is cleared
    pointMask_->applyFlags(lastSelection_, makeLabel(static_cast<uint8_t>(labelId)));
    clearHighlight();
    lastSelection_ = {};
    if (hideBtn_)  hideBtn_->setEnabled(false);
    if (labelBtn_) labelBtn_->setEnabled(false);
    saveMask();
    updateStatus(QString(existing ? "  🏷 Added %1 pts to \"%2\"."
                                  : "  🏷 Labeled %1 pts as \"%2\".")
                     .arg(labelled)
                     .arg(name)
                 + (locked ? QString(" (%1 pts of locked sources left untouched)").arg(locked)
                           : QString()));
}

void MainWindow::onUnhideAll()
{
    if (!pointMask_) return;

    // Locked sources keep their flags: clear point by point instead of wiping
    // the mask. (clearAll() stays the fast path when nothing is locked.)
    uint64_t kept = 0;
    const SourceMask sm = sourceState_ ? sourceState_->mask() : SourceMask{};
    if (sm.anyLocked() && cloud_) {
        SelectionResult flagged;
        for (int ni = 0; ni < cloud_->nodeCount(); ++ni) {
            const uint8_t* fl = pointMask_->nodeFlags(ni);
            if (!fl) continue;
            const uint32_t n = cloud_->node(ni).pointCount;
            auto& v = flagged.byNode[ni];
            for (uint32_t j = 0; j < n; ++j) if (fl[j]) v.push_back(j);
            flagged.totalSelected += v.size();
            if (v.empty()) flagged.byNode.erase(ni);
        }
        kept = restrictSelection(*cloud_, flagged, sm.locked);   // flagged points that stay
        pointMask_->clearFlags(flagged, 0x00);
    } else {
        pointMask_->clearAll();
    }
    clearHighlight();
    lastSelection_ = {};
    if (hideBtn_)      hideBtn_->setEnabled(false);
    if (labelBtn_)     labelBtn_->setEnabled(false);
    saveMask();
    updateStatus(kept ? QString("  ↺ Flags cleared (%1 pts of locked sources left untouched).").arg(kept)
                      : QString("  ↺ All flags cleared."));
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
    restrictToVisible(result);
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

// ── Tress (braid) detector ─────────────────────────────────────────────────────

void MainWindow::onTressToggled(bool on)
{
    tressPicking_ = on;
    if (on) {
        knnPicking_ = radiusPicking_ = planePicking_ = false;
        if (knnBtn_)    knnBtn_->setChecked(false);
        if (radiusBtn_) radiusBtn_->setChecked(false);
        if (planeBtn_)  planeBtn_->setChecked(false);
        if (lassoOverlay_) lassoOverlay_->setActive(false);
        if (lassoBtn_)     lassoBtn_->setChecked(false);
        updateStatus("  🧵 Click near a suspected tress to search around it...");
    } else {
        updateStatus();
    }
}

// Threshold dialog. Every Params field is exposed: braid geometry varies a lot
// between instruments and scenes, so the stock values are a starting point, not
// an answer. Pair this with the rejection tally the status bar prints after
// each run — it names the criterion that is throwing braids away.
#include <QDialog>
#include <QFormLayout>
#include <QDialogButtonBox>

void MainWindow::onTressParamsClicked()
{
    QDialog dlg(this);
    dlg.setWindowTitle("Tress detector — thresholds");

    auto* form = new QFormLayout(&dlg);

    auto addD = [&](const char* label, float v, double lo, double hi,
                    double step, int dec, const char* tip) {
        auto* sp = new QDoubleSpinBox(&dlg);
        sp->setRange(lo, hi); sp->setSingleStep(step);
        sp->setDecimals(dec); sp->setValue(v);
        sp->setToolTip(QString::fromUtf8(tip));
        form->addRow(QString::fromUtf8(label), sp);
        return sp;
    };
    auto addI = [&](const char* label, int v, int lo, int hi, const char* tip) {
        auto* sp = new QSpinBox(&dlg);
        sp->setRange(lo, hi); sp->setValue(v);
        sp->setToolTip(QString::fromUtf8(tip));
        form->addRow(QString::fromUtf8(label), sp);
        return sp;
    };

    const TressDetector::Params& p = tressParams_;

    auto* radius   = addD("Search radius (m)", p.radius, 0.5, 50.0, 1.0, 1,
        "Sphere searched around the clicked point.");
    auto* clear    = addD("Ground clearance (m)", p.groundClearance, 0.0, 2.0, 0.05, 2,
        "Points this close to the local ground are dropped, so a person's feet\n"
        "do not weld their braid onto the ground. 0 disables ground removal.");
    auto* gcell    = addD("Ground cell (m)", p.groundCellSize, 0.1, 5.0, 0.1, 2,
        "Column size used to estimate the local ground height.\n"
        "Smaller follows rougher terrain but is fooled by dense clutter.");
    auto* tol      = addD("Cluster tolerance (m)", p.clusterTol, 0.02, 2.0, 0.05, 2,
        "Connectivity distance. Lower it to pull braids apart from each other\n"
        "or off nearby geometry; raise it to hold a sparse braid together.");
    auto* minH     = addD("Min height (m)", p.minHeight, 0.05, 5.0, 0.05, 2,
        "Shorter clusters are ignored. Lower it to catch braid fragments.");
    auto* maxH     = addD("Max height (m)", p.maxHeight, 0.5, 20.0, 0.5, 2,
        "Taller clusters are ignored — this is what keeps poles and\n"
        "lamp posts out. Raise it only if braids are being cut off.");
    auto* aspect   = addD("Min vertical aspect", p.minVerticalAspect, 0.5, 20.0, 0.1, 2,
        "height / max(width, depth). Lower it for stubbier braids.");
    auto* lin      = addD("Min linearity", p.linearityMin, 0.0, 1.0, 0.05, 2,
        "(λ2−λ1)/λ2 — 1 is a perfect filament, 0 a blob or a flat sheet.\n"
        "Lower it for braids captured as wide blades.");
    auto* vert     = addD("Min verticality", p.verticalityMin, 0.0, 1.0, 0.05, 2,
        "|principal axis · Z| — 1 is exactly upright, 0.70 ≈ within 45°.\n"
        "Lower it for leaning braids.");
    auto* tube     = addD("Max thickness (m)", p.maxTubeRadius, 0.02, 3.0, 0.05, 2,
        "RMS distance from the fitted line. Raise it for fatter braids.");
    auto* minPts   = addI("Min points", p.minClusterPts, 4, 100000,
        "Clusters with fewer points are ignored (PCA needs at least 4).");
    auto* maxPts   = addI("Max points", p.maxClusterPts, 100, 5000000,
        "Clusters with more points are treated as real geometry.\n"
        "Raise it if people scanned close-up are being rejected as 'too big'.");
    auto* rDepth   = addI("Refine levels", p.refineDepth, 0, 4,
        "Re-cluster rejected clusters at a finer tolerance this many times,\n"
        "to split braids fused with a neighbour. 0 disables refinement.");
    auto* rFactor  = addD("Refine factor", p.refineFactor, 0.1, 0.9, 0.05, 2,
        "Tolerance shrink per refinement level.");
    auto* rMaxPts  = addI("Refine max points", p.refineMaxPts, 100, 5000000,
        "Never refine a cluster bigger than this (keeps façades from\n"
        "being re-clustered over and over).");

    auto* box = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel
                                     | QDialogButtonBox::RestoreDefaults, &dlg);
    form->addRow(box);
    connect(box, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    connect(box, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    connect(box->button(QDialogButtonBox::RestoreDefaults), &QPushButton::clicked,
            [&]() {
                const TressDetector::Params d;
                radius->setValue(d.radius);       clear->setValue(d.groundClearance);
                gcell->setValue(d.groundCellSize); tol->setValue(d.clusterTol);
                minH->setValue(d.minHeight);      maxH->setValue(d.maxHeight);
                aspect->setValue(d.minVerticalAspect);
                lin->setValue(d.linearityMin);    vert->setValue(d.verticalityMin);
                tube->setValue(d.maxTubeRadius);  minPts->setValue(d.minClusterPts);
                maxPts->setValue(d.maxClusterPts); rDepth->setValue(d.refineDepth);
                rFactor->setValue(d.refineFactor); rMaxPts->setValue(d.refineMaxPts);
            });

    if (dlg.exec() != QDialog::Accepted) return;

    tressParams_.radius            = static_cast<float>(radius->value());
    tressParams_.groundClearance   = static_cast<float>(clear->value());
    tressParams_.groundCellSize    = static_cast<float>(gcell->value());
    tressParams_.clusterTol        = static_cast<float>(tol->value());
    tressParams_.minHeight         = static_cast<float>(minH->value());
    tressParams_.maxHeight         = static_cast<float>(maxH->value());
    tressParams_.minVerticalAspect = static_cast<float>(aspect->value());
    tressParams_.linearityMin      = static_cast<float>(lin->value());
    tressParams_.verticalityMin    = static_cast<float>(vert->value());
    tressParams_.maxTubeRadius     = static_cast<float>(tube->value());
    tressParams_.minClusterPts     = minPts->value();
    tressParams_.maxClusterPts     = maxPts->value();
    tressParams_.refineDepth       = rDepth->value();
    tressParams_.refineFactor      = static_cast<float>(rFactor->value());
    tressParams_.refineMaxPts      = rMaxPts->value();

    // The toolbar spin box is the same setting — keep the two in step.
    if (tressRadiusSpin_) tressRadiusSpin_->setValue(tressParams_.radius);
}

void MainWindow::onTressPick(QPointF pos)
{
    if (!tressDetector_ || tressDetector_->isRunning()) {
        updateStatus("  ⚠ Tress detection already running, please wait…");
        return;
    }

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

    // The click only resolves a screen position to a 3-D point (it must land
    // near currently-rendered geometry); the search that follows still walks
    // the FULL out-of-core octree, so braids in unloaded nodes are found too.
    tressParams_.radius = static_cast<float>(tressRadiusSpin_->value());

    tressBtn_->setEnabled(false);
    updateStatus(QString("  ⏳ Searching tresse within %1 m…").arg(tressParams_.radius));
    tressDetector_->startDetection(static_cast<float>(wp[0]),
                                   static_cast<float>(wp[1]),
                                   static_cast<float>(wp[2]), tressParams_);
}

void MainWindow::onTressDetectionComplete(SelectionResult result, TressStats stats)
{
    tressBtn_->setEnabled(true);
    lastTressStats_ = stats;
    restrictToVisible(result);

    // Always show the tally: on a miss it says which threshold to loosen, and
    // on a hit it says how much was thrown away to get there.
    if (result.byNode.empty()) {
        updateStatus(QString("  ✔ No tresse here — %1  (⚙ to adjust)")
                         .arg(stats.summary()));
        return;
    }
    lastSelection_ = result;
    if (hideBtn_)  hideBtn_->setEnabled(true);
    if (labelBtn_) labelBtn_->setEnabled(true);
    // Magenta highlight to distinguish from lasso/plane (yellow) and noise (orange)
    highlightSelection(result, 230, 0, 230);
    updateStatus(
        QString("  🧵 %1 pts in %2 nodes — %3 — click Hide or Label")
            .arg(result.totalSelected)
            .arg(result.byNode.size())
            .arg(stats.summary()));
}

// ── KPConv AI classifier ──────────────────────────────────────────────────────
#ifdef HAVE_ONNXRUNTIME
#include <QDockWidget>
#include <QTreeWidget>
#include <QHeaderView>
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QMenu>
#include <QPixmap>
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
    QSettings settings;   // organisation / application set in main()
    QString modelPath = settings.value("kpconv/modelPath").toString();

    if (modelPath.isEmpty() || !QFileInfo::exists(modelPath)) {
        modelPath = chooseKPConvModel(this, modelPath);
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
    updateStatus(QString("  🤖 Click a point to classify the surrounding %1 m sphere with KPConv (Δ %2 m, tile %3 m)…")
                     .arg(kpconvRadiusSpin_->value(), 0, 'f', 1)
                     .arg(kpconvSpacingSpin_->value(), 0, 'f', 2)
                     .arg(kpconvTileSpin_->value(), 0, 'f', 1));
}

void MainWindow::onKPConvModelLoaded()
{
    if (!kpconvClassifier_ || !kpconvSpacingSpin_) return;

    // V2's input grid is fixed by its own calibration (input_grid_m in its
    // contract), not a free parameter the way V1's voxel spacing is — so the
    // spinner is disabled and pinned to that value instead of being quietly
    // ignored by startClassification().
    const bool isV2 = kpconvClassifier_->modelKind() == ModelKind::V2;
    kpconvSpacingSpin_->setEnabled(!isV2);
    if (isV2) {
        kpconvSpacingSpin_->setValue(0.08);
        kpconvSpacingSpin_->setToolTip(
            "Dimensione della griglia di input, fissata dalla calibrazione del\n"
            "modello v2 (0.08 m) — non è un parametro libero per questo modello.");
    } else {
        kpconvSpacingSpin_->setToolTip(
            "Point spacing of the input fed to KPConv.\n"
            "Points are grouped in cubes of this size; each cube becomes one input\n"
            "point at the average position of its points.  Every point of the cloud\n"
            "then takes the class of its cube.\n\n"
            "Increase it to reduce false detections on dense or noisy clouds whose\n"
            "characteristics differ from the training data (default 0.10 m).");
    }
}

void MainWindow::onKPConvClassificationComplete(std::vector<SelectionResult> perClass)
{
    if (kpconvBtn_) kpconvBtn_->setEnabled(true);

    uint64_t total = 0;
    for (auto& sr : perClass) { restrictToVisible(sr); total += sr.totalSelected; }
    if (total == 0) {
        updateStatus("  ⚠ AI classify: no points classified.");
        return;
    }

    KPConvRun run = kpconvPending_;
    run.id       = kpconvNextRunId_++;
    run.perClass = std::move(perClass);
    kpconvRuns_.push_back(std::move(run));
    addKPConvTreeItem(static_cast<int>(kpconvRuns_.size()) - 1);

    if (kpconvDock_) kpconvDock_->show();
    refreshKPConvOverlay();
    updateStatus(QString("  🤖 KPConv run #%1: %2 pts classified — tick classes in the panel, "
                         "then \"Use as selection\" to Hide / Label")
                     .arg(kpconvRuns_.back().id)
                     .arg(total));
}

// ── KPConv results panel ──────────────────────────────────────────────────────

namespace {
constexpr int kRunIdRole = Qt::UserRole;       // on run and class items
constexpr int kClassRole = Qt::UserRole + 1;   // on class items only (-1 on runs)
}

void MainWindow::setupKPConvPanel()
{
    kpconvDock_ = new QDockWidget("AI classifications", this);
    kpconvDock_->setObjectName("kpconvDock");
    kpconvDock_->setFeatures(QDockWidget::DockWidgetClosable | QDockWidget::DockWidgetMovable);

    auto* panel = new QWidget(kpconvDock_);
    auto* lay   = new QVBoxLayout(panel);
    lay->setContentsMargins(4, 4, 4, 4);

    kpconvTree_ = new QTreeWidget(panel);
    kpconvTree_->setColumnCount(2);
    kpconvTree_->setHeaderLabels({ "Run / class", "Points" });
    kpconvTree_->header()->setSectionResizeMode(0, QHeaderView::Stretch);
    kpconvTree_->header()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
    kpconvTree_->header()->setStretchLastSection(false);
    kpconvTree_->setSelectionMode(QAbstractItemView::ExtendedSelection);
    kpconvTree_->setContextMenuPolicy(Qt::CustomContextMenu);
    lay->addWidget(kpconvTree_);

    auto* row1 = new QHBoxLayout;
    auto* allBtn  = new QPushButton("Show all");
    auto* noneBtn = new QPushButton("Hide all");
    row1->addWidget(allBtn);
    row1->addWidget(noneBtn);
    lay->addLayout(row1);

    auto* useBtn = new QPushButton("Use ticked as selection");
    useBtn->setToolTip("Union of every ticked class becomes the active selection for Hide / Label.");
    lay->addWidget(useBtn);

    auto* row2 = new QHBoxLayout;
    auto* removeBtn = new QPushButton("Remove run");
    removeBtn->setToolTip("Discard the runs of the highlighted rows.");
    auto* clearBtn  = new QPushButton("Clear all");
    row2->addWidget(removeBtn);
    row2->addWidget(clearBtn);
    lay->addLayout(row2);

    kpconvDock_->setWidget(panel);
    addDockWidget(Qt::RightDockWidgetArea, kpconvDock_);
    kpconvDock_->hide();

    connect(kpconvTree_, &QTreeWidget::itemChanged, this, &MainWindow::onKPConvItemChanged);
    connect(kpconvTree_, &QWidget::customContextMenuRequested,
            this, &MainWindow::onKPConvTreeContextMenu);
    connect(allBtn,  &QPushButton::clicked, this, [this] { setAllKPConvChecks(true);  });
    connect(noneBtn, &QPushButton::clicked, this, [this] { setAllKPConvChecks(false); });
    connect(useBtn,  &QPushButton::clicked, this, &MainWindow::useCheckedKPConvAsSelection);
    connect(clearBtn, &QPushButton::clicked, this, &MainWindow::clearKPConvRuns);
    connect(removeBtn, &QPushButton::clicked, this, [this] {
        std::unordered_set<int> ids;
        for (auto* it : kpconvTree_->selectedItems())
            ids.insert(it->data(0, kRunIdRole).toInt());
        if (ids.empty()) return;
        kpconvRuns_.erase(std::remove_if(kpconvRuns_.begin(), kpconvRuns_.end(),
                              [&](const KPConvRun& r) { return ids.count(r.id) != 0; }),
                          kpconvRuns_.end());
        for (int t = kpconvTree_->topLevelItemCount() - 1; t >= 0; --t)
            if (ids.count(kpconvTree_->topLevelItem(t)->data(0, kRunIdRole).toInt()))
                delete kpconvTree_->takeTopLevelItem(t);
        refreshKPConvOverlay();
    });

    // Toolbar button mirrors the dock's visibility (the dock can be closed by its ×).
    if (kpconvPanelBtn_) {
        connect(kpconvPanelBtn_, &QPushButton::toggled, kpconvDock_, &QDockWidget::setVisible);
        connect(kpconvDock_, &QDockWidget::visibilityChanged, kpconvPanelBtn_, [this](bool v) {
            // visibilityChanged(false) also fires when the dock is merely tabbed away
            kpconvPanelBtn_->setChecked(v || !kpconvDock_->isHidden());
        });
    }
}

void MainWindow::addKPConvTreeItem(int runIndex)
{
    const KPConvRun& run = kpconvRuns_[runIndex];
    kpconvTreeUpdating_ = true;

    uint64_t total = 0;
    for (auto& sr : run.perClass) total += sr.totalSelected;

    auto* runItem = new QTreeWidgetItem(kpconvTree_);
    runItem->setText(0, QString("#%1  r %2 m · Δ %3 m · tile %4 m")
                            .arg(run.id)
                            .arg(run.radius, 0, 'f', 1)
                            .arg(run.spacing, 0, 'f', 2)
                            .arg(run.tileRadius, 0, 'f', 1));
    runItem->setText(1, QString::number(total));
    runItem->setToolTip(0, QString("Centre (%1, %2, %3)")
                               .arg(run.cx, 0, 'f', 2).arg(run.cy, 0, 'f', 2).arg(run.cz, 0, 'f', 2));
    runItem->setData(0, kRunIdRole, run.id);
    runItem->setData(0, kClassRole, -1);
    runItem->setFlags(Qt::ItemIsEnabled | Qt::ItemIsSelectable
                    | Qt::ItemIsUserCheckable | Qt::ItemIsAutoTristate);

    for (int c = 0; c < KPConvClassifier::NUM_CLASSES; ++c) {
        const SelectionResult& sr = run.perClass[c];
        if (sr.totalSelected == 0) continue;
        uint8_t r, g, b;
        KPConvClassifier::classColor(c, r, g, b);
        QPixmap swatch(12, 12);
        swatch.fill(QColor(r, g, b));

        auto* item = new QTreeWidgetItem(runItem);
        item->setIcon(0, QIcon(swatch));
        item->setText(0, KPConvClassifier::className(c));
        item->setText(1, QString::number(sr.totalSelected));
        item->setData(0, kRunIdRole, run.id);
        item->setData(0, kClassRole, c);
        item->setFlags(Qt::ItemIsEnabled | Qt::ItemIsSelectable | Qt::ItemIsUserCheckable);
        item->setCheckState(0, Qt::Checked);
    }
    runItem->setExpanded(true);
    kpconvTreeUpdating_ = false;
}

void MainWindow::onKPConvItemChanged(QTreeWidgetItem*, int column)
{
    if (column != 0 || kpconvTreeUpdating_) return;
    // Ticking a run emits one itemChanged per child: coalesce into one rebuild.
    if (kpconvOverlayQueued_) return;
    kpconvOverlayQueued_ = true;
    QTimer::singleShot(0, this, [this] {
        kpconvOverlayQueued_ = false;
        refreshKPConvOverlay();
    });
}

void MainWindow::onKPConvTreeContextMenu(const QPoint& pos)
{
    QTreeWidgetItem* item = kpconvTree_->itemAt(pos);
    if (!item) return;
    const int cls = item->data(0, kClassRole).toInt();

    QMenu menu(this);
    if (cls >= 0) {
        const QString name = KPConvClassifier::className(cls);
        menu.addAction(QString("Show only \"%1\" (all runs)").arg(name), this, [this, cls] {
            setAllKPConvChecks(false);
            setAllKPConvChecks(true, cls);
        });
        menu.addAction(QString("Hide \"%1\" (all runs)").arg(name), this, [this, cls] {
            kpconvTreeUpdating_ = true;
            for (int t = 0; t < kpconvTree_->topLevelItemCount(); ++t) {
                auto* runItem = kpconvTree_->topLevelItem(t);
                for (int k = 0; k < runItem->childCount(); ++k)
                    if (runItem->child(k)->data(0, kClassRole).toInt() == cls)
                        runItem->child(k)->setCheckState(0, Qt::Unchecked);
            }
            kpconvTreeUpdating_ = false;
            refreshKPConvOverlay();
        });
    }
    menu.addAction("Show all", this, [this] { setAllKPConvChecks(true); });
    menu.addAction("Hide all", this, [this] { setAllKPConvChecks(false); });
    menu.exec(kpconvTree_->viewport()->mapToGlobal(pos));
}

// onlyClass < 0: every class item; otherwise only items of that class.
void MainWindow::setAllKPConvChecks(bool on, int onlyClass)
{
    if (!kpconvTree_) return;
    kpconvTreeUpdating_ = true;
    for (int t = 0; t < kpconvTree_->topLevelItemCount(); ++t) {
        auto* runItem = kpconvTree_->topLevelItem(t);
        for (int k = 0; k < runItem->childCount(); ++k) {
            auto* item = runItem->child(k);
            if (onlyClass >= 0 && item->data(0, kClassRole).toInt() != onlyClass) continue;
            item->setCheckState(0, on ? Qt::Checked : Qt::Unchecked);
        }
    }
    kpconvTreeUpdating_ = false;
    refreshKPConvOverlay();
}

// Hands every ticked (run, class) pair to LodManager as a colour overlay.
// Nothing is drawn here: LodManager recolours only the points its LOD cut is
// already drawing, so showing many runs costs no extra geometry, RAM or GPU
// buffer.  Where runs overlap, the most recent run that shows a point wins.
void MainWindow::refreshKPConvOverlay()
{
    if (!lodMgr_) return;

    struct Layer { const SelectionResult* sr; int cls; };
    std::vector<Layer> layers;   // newest run first
    if (kpconvTree_) {
        for (int t = kpconvTree_->topLevelItemCount() - 1; t >= 0; --t) {
            auto* runItem = kpconvTree_->topLevelItem(t);
            const int id = runItem->data(0, kRunIdRole).toInt();
            auto run = std::find_if(kpconvRuns_.begin(), kpconvRuns_.end(),
                                    [id](const KPConvRun& r) { return r.id == id; });
            if (run == kpconvRuns_.end()) continue;
            for (int k = 0; k < runItem->childCount(); ++k) {
                auto* item = runItem->child(k);
                if (item->checkState(0) != Qt::Checked) continue;
                const int cls = item->data(0, kClassRole).toInt();
                layers.push_back({ &run->perClass[cls], cls });
            }
        }
    }

    std::shared_ptr<LodManager::ColorOverlay> overlay;
    if (!layers.empty()) {
        overlay = std::make_shared<LodManager::ColorOverlay>();
        for (int c = 0; c < KPConvClassifier::NUM_CLASSES; ++c) {
            auto& rgb = overlay->palette[c];
            KPConvClassifier::classColor(c, rgb[0], rgb[1], rgb[2]);
        }

        // Per node: every (index, class) in newest-first order, then a stable
        // sort by index keeps the newest run's class for duplicated indices.
        std::unordered_map<int, std::vector<std::pair<uint32_t, uint8_t>>> gathered;
        for (const Layer& L : layers)
            for (auto& [nodeIdx, localIdxs] : L.sr->byNode) {
                auto& v = gathered[nodeIdx];
                for (uint32_t li : localIdxs) v.emplace_back(li, uint8_t(L.cls));
            }
        for (auto& [nodeIdx, v] : gathered) {
            std::stable_sort(v.begin(), v.end(),
                             [](const auto& a, const auto& b) { return a.first < b.first; });
            auto& e = overlay->byNode[nodeIdx];
            e.idx.reserve(v.size());
            e.colour.reserve(v.size());
            for (size_t i = 0; i < v.size(); ++i) {
                if (i > 0 && v[i].first == v[i - 1].first) continue;
                e.idx.push_back(v[i].first);
                e.colour.push_back(v[i].second);
            }
        }
    }

    lodMgr_->setColorOverlay(std::move(overlay));
    lodMgr_->updateScene();
    renderWin_->Render();
}

void MainWindow::useCheckedKPConvAsSelection()
{
    SelectionResult sel;
    QStringList names;
    for (int t = 0; t < kpconvTree_->topLevelItemCount(); ++t) {
        auto* runItem = kpconvTree_->topLevelItem(t);
        const int id = runItem->data(0, kRunIdRole).toInt();
        auto run = std::find_if(kpconvRuns_.begin(), kpconvRuns_.end(),
                                [id](const KPConvRun& r) { return r.id == id; });
        if (run == kpconvRuns_.end()) continue;
        for (int k = 0; k < runItem->childCount(); ++k) {
            auto* item = runItem->child(k);
            if (item->checkState(0) != Qt::Checked) continue;
            const int cls = item->data(0, kClassRole).toInt();
            mergeSelection(sel, run->perClass[cls]);
            if (!names.contains(item->text(0))) names << item->text(0);
        }
    }
    restrictToVisible(sel);   // a source switched off since the run stays out
    if (sel.totalSelected == 0) {
        updateStatus("  ⚠ AI classify: no class ticked.");
        return;
    }

    // No highlight actor: the ticked classes are already coloured in the LOD
    // cloud, and a separate actor would upload every selected point.
    lastSelection_ = std::move(sel);
    if (hideBtn_)  hideBtn_->setEnabled(true);
    if (labelBtn_) labelBtn_->setEnabled(true);
    updateStatus(QString("  🤖 KPConv [%1]: %2 pts selected — Hide or Label")
                     .arg(names.join(", "))
                     .arg(lastSelection_.totalSelected));
}

void MainWindow::clearKPConvRuns()
{
    kpconvRuns_.clear();
    if (kpconvTree_) kpconvTree_->clear();
    refreshKPConvOverlay();
}
#endif

// ═════════════════════════════════════════════════════════════════════════════
// File-open support  (added after initial implementation)
// ═════════════════════════════════════════════════════════════════════════════
#include "CloudReader.h"
#include <QMenuBar>
#include <QMenu>
#include <QAction>
#include <QActionGroup>
#include <QSignalBlocker>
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
#ifdef HAVE_COPC
        ", COPC .laz (no import needed)"
#endif
#ifdef HAVE_E57
        ", .e57"
#endif
#ifdef HAVE_PDAL
        ", .laz"
#endif
        ", Potree 2.0 (metadata.json) or Potree 1.x (cloud.js) — "
        "no import needed"
    );

    auto* mergeAct = fileMenu->addAction("Import && &merge clouds…",
                                          QKeySequence("Ctrl+Shift+O"),
                                          this, &MainWindow::onMergeFiles);
    mergeAct->setToolTip("Combine several .las / .e57 or .ooc files into one .ooc to view "
                         "them together; every point remembers which file it came "
                         "from (Color by → Source file, per-source export)");
    mergeAct->setEnabled(RustImporter::compiledIn());

    auto* appendAct = fileMenu->addAction("&Add registered data to this cloud…",
                                           this, &MainWindow::onAppendData);
    appendAct->setToolTip("Insert .las / .e57 / .ooc files that are already in this "
                          "cloud's coordinate system into its octree, rewriting only "
                          "the parts that change; each file becomes a source");
    appendAct->setEnabled(RustImporter::compiledIn());

    auto* alignAct = fileMenu->addAction("Import and a&lign data to this cloud…",
                                          this, &MainWindow::onImportAlign);
    alignAct->setToolTip("Add .las / .e57 / .ooc data that is NOT yet registered to this "
                         "cloud: align it with homologous points and G-ICP (rigid "
                         "transformation), then insert it");
    alignAct->setEnabled(RustImporter::compiledIn());

    auto* optimizeAct = fileMenu->addAction("O&ptimize file size…",
                                             this, &MainWindow::onOptimizeFile);
    optimizeAct->setToolTip("Check whether this .ooc holds obsolete data (left behind when data "
                            "is added) and, if it does, remove it to make the file smaller; "
                            "hidden points, labels, source settings and other sidecars are kept");
    optimizeAct->setEnabled(RustImporter::compiledIn());

    fileMenu->addSeparator();

    auto* exportAct = fileMenu->addAction("&Export cloud…",
                                          QKeySequence("Ctrl+E"),
                                          this, &MainWindow::onExportCloud);
    exportAct->setToolTip("Write this cloud back out as LAS/LAZ or E57, "
                          "with every attribute and header it carries");

    auto* exportSrcAct = fileMenu->addAction("Export &sources…",
                                             QKeySequence("Ctrl+Shift+E"),
                                             this, &MainWindow::onExportSources);
    exportSrcAct->setToolTip("Write chosen sources of this cloud — the files imported, merged, added "
                             "or aligned into it — to LAS, LAZ or E57, one file each or all in one, "
                             "in the cloud's coordinates or in the ones they had before alignment, "
                             "with their registration matrices");

    fileMenu->addSeparator();

    auto* metricsAct = fileMenu->addAction("Storage &metrics…",
                                           this, &MainWindow::onShowStorageMetrics);
    metricsAct->setToolTip("Measure what this file's storage format costs to read");

    fileMenu->addSeparator();
#ifdef HAVE_ONNXRUNTIME
    fileMenu->addAction("Set AI model (KPConv)…", this, [this] {
        QSettings settings;   // organisation / application set in main()
        QString current = settings.value("kpconv/modelPath").toString();
        const QString path = chooseKPConvModel(this, current);
        if (!path.isEmpty()) {
            settings.setValue("kpconv/modelPath", path);
            if (kpconvClassifier_) kpconvClassifier_->setModelPath(path);
            updateStatus("  🤖 AI model set: " + QFileInfo(path).fileName());
        }
    });
    fileMenu->addSeparator();
#endif
    fileMenu->addAction("&Quit", QKeySequence::Quit, qApp, &QApplication::quit);

    // ── View → Color by ──────────────────────────────────────────────────────
    //   One place to pick what a point's colour means: its stored RGB, height,
    //   local density, or — for a file imported with attributes (OOC1 v3) —
    //   any per-point field the source actually carries. The attribute entries
    //   are created once here (kAllAttrFields is fixed) and individually
    //   enabled/hidden per loaded file by refreshColorByMenu(), so the menu is
    //   always an honest list of what THIS file supports, not a generic one.
    auto* viewMenu = menuBar()->addMenu("&View");
    colorByMenu_  = viewMenu->addMenu("Colo&r by");
    colorByGroup_ = new QActionGroup(this);
    colorByGroup_->setExclusive(true);

    auto addColorByAction = [&](const QString& text, const QString& tip, int kind) {
        auto* act = colorByMenu_->addAction(text);
        act->setCheckable(true);
        act->setToolTip(tip);
        act->setProperty("colorByKind", kind);   // 0=Rgb 1=Elevation 2=Density 3=Attribute
        colorByGroup_->addAction(act);
        return act;
    };

    colorByRgbAct_ = addColorByAction("&Original colour",
        "The colour stored per point at import: the source file's RGB, or an "
        "elevation ramp baked in once at import time for a file that had none.",
        0);
    colorByRgbAct_->setChecked(true);

    addColorByAction("&Elevation",
        "Recolour by height (blue = low, red = high), independent of "
        "whatever colour is stored per point.",
        1);

    colorByDensityAct_ = addColorByAction("&Density",
        "Colour by local point density (log scale). Same as the toolbar "
        "◈ Density button — the two stay in sync.",
        2);

    colorByMenu_->addSeparator();

    // Attribute entries: present for every field this build knows how to
    // decode, but only ENABLED for the ones the currently loaded file
    // actually carries — see refreshColorByMenu(), called after every load.
    for (AttrField f : kAllAttrFields) {
        auto* act = addColorByAction(attrFieldLabel(f), attrFieldTooltip(f), 3);
        act->setProperty("attrField", static_cast<int>(f));
        act->setEnabled(false);
        act->setVisible(false);
        colorByAttrActs_.push_back({act, f});
    }

    connect(colorByGroup_, &QActionGroup::triggered,
            this, &MainWindow::onColorByTriggered);

    // ── Help ─────────────────────────────────────────────────────────────────
    auto* helpMenu = menuBar()->addMenu("&Help");
    auto* aboutAct = helpMenu->addAction("&About PointSilva Studio…", this, [this] {
        AboutDialog(this).exec();
    });
    aboutAct->setMenuRole(QAction::AboutRole);   // macOS: in the application menu
}

// ── onColorByTriggered / refreshColorByMenu ──────────────────────────────────

void MainWindow::onColorByTriggered(QAction* act)
{
    if (!lodMgr_ || !act) return;

    const int kind = act->property("colorByKind").toInt();

    if (kind == 2) {
        // Density has its own toolbar control (lazy compute + sidecar cache,
        // colour-scale widget); the menu entry just drives that same button
        // rather than duplicating its logic. onDensityToggled() syncs this
        // action's checked state back once the map is ready.
        if (densityBtn_ && !densityBtn_->isChecked())
            densityBtn_->setChecked(true);
        return;
    }

    // Any other selection replaces density outright. Unchecking the button
    // with signals blocked avoids onDensityToggled() also firing and setting
    // Rgb, which setColorMode()/setAttributeColorMode() below would then have
    // to immediately override — same end state, one less redundant rebuild.
    if (densityBtn_ && densityBtn_->isChecked()) {
        const QSignalBlocker block(densityBtn_);
        densityBtn_->setChecked(false);
        if (densityScale_) densityScale_->setVisible(false);
    }

    if (kind == 0) {
        lodMgr_->setColorMode(LodManager::ColorMode::Rgb);
    } else if (kind == 1) {
        lodMgr_->setColorMode(LodManager::ColorMode::Elevation);
    } else if (static_cast<AttrField>(act->property("attrField").toInt()) == AttrField::SourceFile) {
        // Not the attribute path: the source id is already in every point, and
        // the colours are the user's (SourceCombo), not the fixed palette.
        lodMgr_->setColorMode(LodManager::ColorMode::Source);
    } else {
        lodMgr_->setAttributeColorMode(
            static_cast<AttrField>(act->property("attrField").toInt()));
    }
    if (sourceCombo_)
        sourceCombo_->setColorByActive(lodMgr_->colorMode() == LodManager::ColorMode::Source);
    lodMgr_->updateScene();
    renderWin_->Render();
}

void MainWindow::refreshColorByMenu()
{
    if (!colorByMenu_) return;

    auto* ooc = cloud_ ? dynamic_cast<OocCloud*>(cloud_.get()) : nullptr;
    for (auto& entry : colorByAttrActs_) {
        const bool avail = ooc && attrFieldAvailable(*ooc, entry.field);
        entry.action->setVisible(avail);
        entry.action->setEnabled(avail);
    }

    // The LodManager just (re)created for this cloud_ always starts at
    // ColorMode::Rgb — reflect that rather than re-issuing a redundant call.
    if (colorByRgbAct_) colorByRgbAct_->setChecked(true);
    if (sourceCombo_)   sourceCombo_->setColorByActive(false);

    // A merged file is opened coloured by scan: telling the scans apart is
    // what merging them is for, and the colour is one click away from RGB.
    if (ooc && ooc->isMultiSource() && lodMgr_) {
        for (auto& e : colorByAttrActs_) {
            if (e.field != AttrField::SourceFile || !e.action->isEnabled()) continue;
            e.action->setChecked(true);
            lodMgr_->setColorMode(LodManager::ColorMode::Source);
            if (sourceCombo_) sourceCombo_->setColorByActive(true);
            break;
        }
    }
}

// ── Merged sources: colour / visibility / lock ───────────────────────────────

void MainWindow::refreshSourcePanel()
{
    if (sourceCombo_) sourceCombo_->setState(nullptr);
    delete sourceState_;
    sourceState_ = nullptr;

    auto* ooc = cloud_ ? dynamic_cast<OocCloud*>(cloud_.get()) : nullptr;
    const bool multi = ooc && ooc->isMultiSource();
    if (sourceComboAct_) sourceComboAct_->setVisible(multi);
    if (!multi || !lodMgr_) return;

    sourceState_ = new SourceState(this);
    for (const auto& d : ooc->sources()) sourceState_->addSource(d.id, d.file);
    const QString sidecar = cloudPath_ + ".ooc1sources";
    sourceState_->load(sidecar);
    if (sourceCombo_) sourceCombo_->setState(sourceState_);

    SourceState* st = sourceState_;
    lodMgr_->setSourceVisibility(st->mask().visible);
    lodMgr_->setSourcePalette(st->palette());

    auto redraw = [this]() {
        if (!lodMgr_) return;
        lodMgr_->updateScene();
        renderWin_->Render();
    };

    connect(st, &SourceState::changed, this, [st, sidecar]() { st->save(sidecar); });

    connect(st, &SourceState::colorsChanged, this, [this, st, redraw]() {
        if (!lodMgr_) return;
        lodMgr_->setSourcePalette(st->palette());
        // Picking a colour only means something in the mode that shows it.
        if (lodMgr_->colorMode() != LodManager::ColorMode::Source) {
            for (auto& e : colorByAttrActs_)
                if (e.field == AttrField::SourceFile && e.action->isEnabled()) {
                    e.action->trigger();    // → onColorByTriggered: Source mode + redraw
                    return;
                }
        }
        redraw();
    });

    connect(st, &SourceState::visibilityChanged, this, [this, st, redraw]() {
        if (!lodMgr_) return;
        lodMgr_->setSourceVisibility(st->mask().visible);
        // A selection made before a source went off must not keep its points.
        if (!lastSelection_.byNode.empty()) {
            const uint64_t dropped = restrictToVisible(lastSelection_);
            if (dropped) {
                const bool any = !lastSelection_.byNode.empty();
                if (hideBtn_)  hideBtn_->setEnabled(any);
                if (labelBtn_) labelBtn_->setEnabled(any);
                if (any) highlightSelection(lastSelection_); else clearHighlight();
            }
        }
        updateStatus(QString("  👁 %1 / %2 sources visible")
                         .arg(st->visibleCount()).arg(st->count()));
        redraw();
    });
}

uint64_t MainWindow::restrictToVisible(SelectionResult& sel)
{
    if (!sourceState_ || !cloud_ || sel.byNode.empty()) return 0;
    return restrictSelection(*cloud_, sel, sourceState_->mask().hiddenSet());
}

uint64_t MainWindow::skipLocked(SelectionResult& sel)
{
    if (!sourceState_ || !cloud_ || sel.byNode.empty()) return 0;
    return restrictSelection(*cloud_, sel, sourceState_->mask().locked);
}

// ── onExportCloud ────────────────────────────────────────────────────────────
//   Writes the loaded cloud back out to LAS/LAZ or E57.
//
//   Only an OocCloud can be exported, and only one that was imported with
//   attributes. The other backends read their own standard formats in place —
//   a COPC or Potree dataset already IS a shareable file, and re-emitting it
//   through this path would only degrade it.
void MainWindow::onExportCloud()
{
    if (!cloud_) return;

    auto* ooc = dynamic_cast<OocCloud*>(cloud_.get());
    if (!ooc) {
        QMessageBox::information(this, "Export",
            QString("%1 files are already in a standard, shareable format and "
                    "are read in place — there is nothing to convert.")
                .arg(cloud_->backendName()));
        return;
    }

    // A merged file is exported one source at a time, each back to its own
    // format: the dialog then starts with a choice of source.
    const bool multi = ooc->attrSchema() == OocAttrSchema::Multi;
    if (multi) {
        bool any = false;
        for (const auto& d : ooc->sources())
            any |= CloudWriter::canExportLas(*ooc, d.id) || CloudWriter::canExportE57(*ooc, d.id);
        if (!any) {
            QMessageBox::warning(this, "Cannot export",
                                 ooc->isMultiSource()
                                     ? "None of the merged sources can be written back to its "
                                       "original format."
                                     : CloudWriter::describeExportability(*ooc));
            return;
        }
    } else if (!CloudWriter::canExportLas(*ooc) && !CloudWriter::canExportE57(*ooc)) {
        QMessageBox::warning(this, "Cannot export",
                             CloudWriter::describeExportability(*ooc));
        return;
    }

    // ── Options ──────────────────────────────────────────────────────────────
    QDialog dlg(this);
    dlg.setWindowTitle("Export cloud");

    QComboBox* srcCombo = nullptr;
    if (multi) {
        srcCombo = new QComboBox(&dlg);
        for (const auto& d : ooc->sources()) {
            const bool ok = CloudWriter::canExportLas(*ooc, d.id) || CloudWriter::canExportE57(*ooc, d.id);
            srcCombo->addItem(QString("%1 — %2 points%3")
                                  .arg(d.file).arg(d.pointCount)
                                  .arg(ok ? "" : " (not exportable)"),
                              d.id);
        }
    }
    auto currentSource = [&]() { return srcCombo ? srcCombo->currentData().toInt() : -1; };
    auto sourceHasIndex = [&]() {
        if (!multi) return ooc->hasSourceIndex();
        const OocSourceDesc* d = ooc->source(currentSource());
        return d && d->hasSourceIndex;
    };

    auto* what = new QLabel(&dlg);
    what->setWordWrap(true);

    auto* orderBox = new QCheckBox("Restore original record order", &dlg);
    auto refresh = [&] {
        what->setText(CloudWriter::describeExportability(*ooc, currentSource()));
        const bool idx = sourceHasIndex();
        orderBox->setChecked(idx);
        orderBox->setEnabled(idx);
        orderBox->setToolTip(idx ? QString()
                                 : "Unavailable: imported without a source index. "
                                   "Re-import with the option enabled to make record "
                                   "order reproducible.");
    };
    refresh();
    if (srcCombo)
        QObject::connect(srcCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
                         &dlg, [&](int) { refresh(); });

    auto* buttons = new QDialogButtonBox(
        QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
    QObject::connect(buttons, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);

    auto* lay = new QVBoxLayout(&dlg);
    if (srcCombo) {
        lay->addWidget(new QLabel("Source to export:", &dlg));
        lay->addWidget(srcCombo);
    }
    lay->addWidget(what);
    lay->addWidget(orderBox);
    lay->addWidget(buttons);
    if (dlg.exec() != QDialog::Accepted) return;

    const int  sourceId = currentSource();
    const bool las = CloudWriter::canExportLas(*ooc, sourceId);
    const bool e57 = CloudWriter::canExportE57(*ooc, sourceId);
    if (!las && !e57) {
        QMessageBox::warning(this, "Cannot export",
                             CloudWriter::describeExportability(*ooc, sourceId));
        return;
    }

    QStringList filters;
    if (las) {
        filters << "LAS point cloud (*.las)";
#ifdef HAVE_COPC
        filters << "LAZ compressed point cloud (*.laz)";
#endif
    }
    if (e57) filters << "E57 point cloud (*.e57)";

    // ── Destination ──────────────────────────────────────────────────────────
    const OocSourceDesc* chosenSrc = ooc->source(sourceId);
    const QString base = chosenSrc ? QFileInfo(chosenSrc->file).completeBaseName()
                                   : QFileInfo(ooc->sourcePath()).completeBaseName();
    QString selected;
    QString outPath = QFileDialog::getSaveFileName(
        this, "Export cloud",
        QFileInfo(ooc->sourcePath()).path() + "/" + base + "_export",
        filters.join(";;"), &selected);
    if (outPath.isEmpty()) return;

    // Qt does not append the filter's extension on every platform, and the
    // exporter dispatches on it — so it is enforced here rather than left to
    // produce a confusing "unsupported export format" a moment later.
    if (QFileInfo(outPath).suffix().isEmpty()) {
        if (selected.contains(".laz"))      outPath += ".laz";
        else if (selected.contains(".e57")) outPath += ".e57";
        else                                outPath += ".las";
    }

    // ── Run ──────────────────────────────────────────────────────────────────
    QProgressDialog prog("Exporting " + QFileInfo(outPath).fileName() + "…",
                         QString(), 0, 100, this);
    prog.setWindowModality(Qt::WindowModal);
    prog.setMinimumDuration(0);
    prog.setCancelButton(nullptr);   // a half-written export is worse than a slow one
    prog.setValue(0);
    QApplication::processEvents();

    ExportOptions opts;
    opts.preserveOrder = orderBox->isChecked();
    opts.sourceId      = sourceId;

    std::atomic<int> pct{0};
    opts.progress = [&pct](int p) { pct.store(p, std::memory_order_relaxed); };

    QString err;
    bool ok = false;
    QFuture<void> fut = QtConcurrent::run([&] {
        ok = CloudWriter::exportTo(*ooc, outPath, opts, &err);
    });

    while (fut.isRunning()) {
        QApplication::processEvents(QEventLoop::AllEvents, 30);
        prog.setValue(pct.load(std::memory_order_relaxed));
    }
    fut.waitForFinished();
    prog.close();

    if (!ok) {
        QMessageBox::critical(this, "Export failed",
                              err.isEmpty() ? "Unknown error" : err);
        return;
    }

    const double mb = QFileInfo(outPath).size() / (1024.0 * 1024.0);
    updateStatus(QString("  💾 Exported %1 (%2 MB)")
                     .arg(QFileInfo(outPath).fileName())
                     .arg(mb, 0, 'f', 1));
    QMessageBox::information(this, "Export complete",
        QString("Wrote %1\n%2 points, %3 MB.")
            .arg(QFileInfo(outPath).fileName())
            .arg(ooc->totalPoints())
            .arg(mb, 0, 'f', 1));
}

// ── onExportSources ──────────────────────────────────────────────────────────
//   The sources a cloud is made of, to LAS / LAZ / E57: chosen in
//   SourceExportDialog, written by SourceExport (native formats through
//   CloudWriter, conversions and combined files by its own writers).
void MainWindow::onExportSources()
{
    auto* ooc = cloud_ ? dynamic_cast<OocCloud*>(cloud_.get()) : nullptr;
    if (!ooc) {
        QMessageBox::information(this, "Export sources", "Open an .ooc cloud first.");
        return;
    }
    bool any = false;
    for (int id : SourceExport::sourceIds(*ooc)) any |= SourceExport::exportable(*ooc, id);
    if (!any) {
        QMessageBox::warning(this, "Export sources",
            "No source of this cloud stores per-point records (it was imported geometry-only); "
            "re-import the original files to export them.");
        return;
    }
    QString status;
    if (SourceExportDialog::execAndRun(*ooc, this, &status, pointMask_.get()) && !status.isEmpty()) updateStatus(status);
}

// ── onShowStorageMetrics ─────────────────────────────────────────────────────
//   Two views of what this file's storage format costs.
//
//   "This session" is the honest one: it counts the node payloads the viewer
//   has genuinely fetched during the session, including analysis reads. It costs nothing to
//   collect — the counters are updated by every loadNodeData call.
//
//   "Run benchmark" then replays a fixed, reproducible traversal so two files
//   can be compared like for like (see CloudBenchmark.h). It resets the
//   counters, which is why the session figures are captured first.
void MainWindow::onShowStorageMetrics()
{
    if (!cloud_) return;

    const CloudMetrics::Snapshot live = cloud_->metrics().snapshot();

    auto mb = [](uint64_t b) { return QString::number(b / (1024.0 * 1024.0), 'f', 2); };

    QString text;
    text += QString("Backend   %1\n").arg(cloud_->backendName());
    text += QString("File      %1\n").arg(QFileInfo(cloud_->sourcePath()).fileName());
    text += QString("Format    %1\n\n").arg(cloud_->formatDetails());

    text += QString("Points    %1\nNodes     %2\nOn disk   %3 MB")
                .arg(cloud_->totalPoints())
                .arg(cloud_->nodeCount())
                .arg(mb(cloud_->storageBytes()));
    if (cloud_->totalPoints())
        text += QString("  (%1 B/point)")
                    .arg(double(cloud_->storageBytes()) / double(cloud_->totalPoints()),
                         0, 'f', 2);
    text += "\n\n";

    const auto* ooc = dynamic_cast<const OocCloud*>(cloud_.get());
    CloudSourceLayout layout = CloudSourceLayout::Unknown;
    if (ooc) {
        layout = ooc->attrSchema() == OocAttrSchema::Multi
            ? (ooc->isMultiSource() ? CloudSourceLayout::Multi : CloudSourceLayout::MultiUnavailable)
            : CloudSourceLayout::Single;
    }
    const std::vector<OocSourceDesc> noSources;
    text += formatCloudAnalysis(*cloud_, layout, ooc ? ooc->sources() : noSources);
    if (ooc) {
        const QString crs = ooc->crsWkt();
        text += "── Coordinate reference system ────────────────────────────\n";
        text += crs.isEmpty() ? "   Not recorded or sources disagree\n\n"
                              : "   " + crs + "\n\n";
    }

    text += "── This session ────────────────────────────────────────────\n";
    if (live.nodeLoads == 0 && live.viewHits == 0) {
        text += "   no node payloads fetched yet\n";
    } else {
        const double totalMs = (live.ioNanos + live.decodeNanos) / 1.0e6;
        text += QString("   node loads        %1\n").arg(live.nodeLoads);
        text += QString("   zero-copy views   %1%2\n")
                    .arg(live.viewHits)
                    .arg(cloud_->isMapped() ? "" : "  (not available on this backend)");
        text += QString("   points served     %1\n").arg(live.pointsDelivered);
        text += QString("   read from file    %1 MB\n").arg(mb(live.storageBytesRead));
        text += QString("   delivered         %1 MB\n").arg(mb(live.pointBytesDelivered));
        text += QString("   fetch time        %1 ms\n").arg(live.ioNanos / 1.0e6, 0, 'f', 1);
        text += QString("   decode time       %1 ms\n").arg(live.decodeNanos / 1.0e6, 0, 'f', 1);
        if (totalMs > 0.0 && live.pointsDelivered)
            text += QString("   effective rate    %1 Mpt/s\n")
                        .arg(double(live.pointsDelivered) / (totalMs * 1000.0), 0, 'f', 2);
    }

    QDialog dlg(this);
    dlg.setWindowTitle("Storage metrics");
    dlg.resize(680, 560);

    auto* view = new QPlainTextEdit(&dlg);
    view->setReadOnly(true);
    view->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
    view->setPlainText(text);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, &dlg);
    auto* centroidBtn = buttons->addButton("Cancel centroid", QDialogButtonBox::ActionRole);
    auto* runBtn  = buttons->addButton("Run benchmark",
                                       QDialogButtonBox::ActionRole);
    runBtn->setToolTip("Replay a fixed traversal of this file and time it");
    runBtn->setEnabled(false);

    auto* centroidStatus = new QLabel("Point centroid: reading all stored points…", &dlg);
    centroidStatus->setTextInteractionFlags(Qt::TextSelectableByMouse);
    centroidStatus->setWordWrap(true);

    auto* lay = new QVBoxLayout(&dlg);
    lay->addWidget(centroidStatus);
    lay->addWidget(view);
    lay->addWidget(buttons);

    std::atomic_bool cancelCentroid{false};
    std::atomic<uint64_t> centroidProgress{0};
    QFutureWatcher<CloudCentroid> centroidWatcher;
    QTimer centroidTimer;
    centroidTimer.setInterval(250);
    connect(&centroidTimer, &QTimer::timeout, &dlg, [&] {
        centroidStatus->setText(QString("Point centroid: reading %1 / %2 stored points…")
            .arg(centroidProgress.load(std::memory_order_relaxed)).arg(cloud_->totalPoints()));
    });
    connect(centroidBtn, &QPushButton::clicked, &dlg, [&] {
        cancelCentroid.store(true, std::memory_order_relaxed);
        centroidBtn->setEnabled(false);
        centroidTimer.stop();
        centroidStatus->setText("Point centroid: cancelling…");
    });
    connect(&centroidWatcher, &QFutureWatcher<CloudCentroid>::finished, &dlg, [&] {
        centroidTimer.stop();
        centroidBtn->setEnabled(false);
        runBtn->setEnabled(true);
        const CloudCentroid result = centroidWatcher.result();
        QString message;
        switch (result.status) {
        case CloudCentroid::Status::Complete:
            message = QString("Point centroid XYZ: (%1, %2, %3) — %4 stored points")
                .arg(QString::number(result.world[0], 'g', 15),
                     QString::number(result.world[1], 'g', 15),
                     QString::number(result.world[2], 'g', 15))
                .arg(result.points);
            break;
        case CloudCentroid::Status::Empty:
            message = "Point centroid unavailable: the cloud has no points.";
            break;
        case CloudCentroid::Status::Cancelled:
            message = "Point centroid calculation cancelled.";
            break;
        case CloudCentroid::Status::ReadError:
            message = QString("Point centroid unavailable: failed to read node %1.").arg(result.node);
            break;
        case CloudCentroid::Status::InvalidPoint:
            message = QString("Point centroid unavailable: non-finite coordinate in node %1.").arg(result.node);
            break;
        case CloudCentroid::Status::InvalidOrigin:
            message = "Point centroid unavailable: non-finite world coordinate.";
            break;
        case CloudCentroid::Status::CountMismatch:
            message = QString("Point centroid unavailable: read %1 points, metadata reports %2.")
                .arg(result.points).arg(cloud_->totalPoints());
            break;
        }
        centroidStatus->setText(message);
        view->appendPlainText("\n── Point centroid ──────────────────────────────────────────\n   "
                              + message + "\n   Includes hidden points; coordinates are in the cloud's world frame."
                              "\n   Analysis reads contribute to future session I/O metrics.");
    });
    connect(buttons, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    connect(&dlg, &QDialog::finished, &dlg, [&] {
        cancelCentroid.store(true, std::memory_order_relaxed);
    });
    connect(runBtn, &QPushButton::clicked, &dlg, [this, view, runBtn] {
        runBtn->setEnabled(false);
        view->appendPlainText("\n── Benchmark ───────────────────────────────"
                              "────────────────\n   running…");
        QApplication::processEvents();

        BenchOptions opt;
        // Bounded so the dialog cannot hang on a billion-point cloud; the CLI
        // (--bench) is the place to run an unbounded, uncontended measurement.
        opt.pointBudget = 10'000'000;
        opt.repeats     = 2;

        BenchResult r;
        ICloudSource* src = cloud_.get();
        QFuture<void> fut = QtConcurrent::run([src, opt, &r] {
            runCloudBenchmark(*src, opt, r);
        });
        while (!fut.isFinished())
            QApplication::processEvents(QEventLoop::AllEvents, 30);
        fut.waitForFinished();

        view->appendPlainText("\n" + formatBenchReport(r));
        view->appendPlainText(
            "   Note: measured inside a live viewer, so background node\n"
            "   loading competes for I/O and CPU. Use --bench for clean runs.");
        runBtn->setEnabled(true);
    });

    ICloudSource* src = cloud_.get();
    centroidWatcher.setFuture(QtConcurrent::run([src, &cancelCentroid, &centroidProgress] {
        return computeCloudCentroid(*src, cancelCentroid, centroidProgress);
    }));
    centroidTimer.start();
    dlg.exec();
    cancelCentroid.store(true, std::memory_order_relaxed);
    centroidWatcher.waitForFinished();
}

// ── onOpenFile ────────────────────────────────────────────────────────────────
void MainWindow::onOpenFile()
{
    QString filter =
        "Point clouds (*.ooc *.las *.laz"
#if defined(HAVE_E57) || defined(HAVE_RUST_IMPORTER)
        " *.e57"
#endif
        " metadata.json cloud.js);;"
        "OOC octree (*.ooc)"
#ifdef HAVE_COPC
        ";;COPC (*.laz *.copc.laz)"
#endif
        ";;LAS (*.las)"
#if defined(HAVE_E57) || defined(HAVE_RUST_IMPORTER)
        ";;E57 (*.e57)"
#endif
#ifdef HAVE_PDAL
        ";;LAZ compressed (*.laz)"
#endif
        ";;Potree 2.0 (metadata.json)"
        ";;Potree 1.x (cloud.js)"
    ;

    // Several files are merged into one multi-source .ooc.
    const QStringList picked = QFileDialog::getOpenFileNames(
        this, "Open point cloud (select several .las/.e57 or .ooc files to merge)", {}, filter);
    if (picked.isEmpty()) return;
    if (picked.size() > 1) {
        if (!prepareMergeMasks(picked)) return;
        const QString merged = mergeCloudsWithDialogs(this, picked);
        if (!merged.isEmpty()) openCloud(merged);
        return;
    }
    QString chosen = picked.first();

    QString ext = QFileInfo(chosen).suffix().toLower();
    QString oocPath;

    if (isDirectlyViewable(chosen)) {
        // No import needed. Either a native .ooc octree, or a COPC file whose
        // own hierarchy is used as the LOD structure — the whole reason to
        // support COPC is that this branch costs nothing at all.
        oocPath = chosen;
    } else if (CloudReader::canRead(chosen) || RustImporter::handles(chosen)) {
        // Convert raw file to .ooc with a progress dialog
        QString dest = chooseImportDestination(this, chosen);
        if (dest.isEmpty()) return;

        if (QFileInfo::exists(dest)) {
            auto btn = QMessageBox::question(this, "Re-import?",
                QString("%1 already exists. Use it?")
                    .arg(QFileInfo(dest).fileName()));
            if (btn == QMessageBox::Yes) { oocPath = dest; }
        }

        if (oocPath.isEmpty()) {
            if (!checkNewCloudSidecars(this, dest)) return;
            // ── Octree shape: chosen here, recorded in the file ──────────────
            //   These are properties of the file being built, not of this
            //   binary, so they are asked once at import and then serialized.
            //   Cancelling the dialog cancels the import: silently falling
            //   back to defaults would produce a file the user did not ask for.
            // ── Peek at file header to decide read strategy ──────────────────
            // .las/.e57 go through the Rust importer unless OOC_IMPORTER=cpp
            // (see RustImporter.h); it probes the file itself, so the dialog
            // below is fed from its summary rather than from CloudReader.
            const bool useRust = RustImporter::shouldUse(chosen);
            BboxInfo bbox;
            OocSourceInfo src;
            // Header reads (an E57's XML and embedded images, a file on a
            // slow cloud-synced folder) can take seconds. Off the UI thread,
            // behind the "working" animation, so the app never just sits
            // there looking dead between the file dialog and the next step.
            QString probeErr;
            bool probeOk = true;
            runWithFlow(this, "Opening " + QFileInfo(chosen).fileName(),
                        "Reading file headers…", [&] {
                if (useRust) {
                    probeOk = RustImporter::probe(chosen, src, bbox, &probeErr);
                } else {
                    bbox = CloudReader::peekBbox(chosen);
                    src  = CloudReader::probeSource(chosen);
                }
            }, 150, nullptr, kProbeShare);
            if (!probeOk) {
                QMessageBox::critical(this, "Import error",
                    probeErr.isEmpty() ? "Cannot read the file header" : probeErr);
                return;
            }

            // ── What the source knows about itself ───────────────────────────
            //   Probed BEFORE the dialog so it can report exactly what this
            //   import will preserve, and reused unchanged by the reader and
            //   the builder afterwards — one description, three consumers, so
            //   the stride the reader emits and the stride the file declares
            //   cannot disagree.

            OocBuildParams params;
            if (!askOocBuildParams(this, params, src, bbox.estimatedPoints)) return;

            // Streaming threshold: use sector-based build when a full in-memory
            // load would exceed what the system can spare. The per-point cost is
            // now geometry PLUS attributes — passing only sizeof(Point3f) would
            // underestimate a LAS import by 3× and choose the in-memory path for
            // a file that cannot fit.
            const uint32_t bytesPerPoint =
                static_cast<uint32_t>(sizeof(Point3f)) + src.attrRecordStride();
            bool useStreaming = CloudReader::shouldUseStreaming(bbox, bytesPerPoint);

            FlowProgressDialog dlg("Importing " + QFileInfo(chosen).fileName(), this);
            dlg.setLabelText(useRust ? QString("Reading file headers…") : QString("Reading points…"));
            dlg.setValue(-1);
            dlg.setWindowModality(Qt::WindowModal);
            dlg.show();
            QApplication::processEvents();

            std::atomic<int64_t> readPts{0}, totalPts{1};
            std::atomic<bool>    inBuildPhase{false};
            ImportProgress       rustProgress(kProbeShare);
            QString err; bool ok = false;

            std::atomic<bool> cancelRust{false};
            QFuture<void> fut = QtConcurrent::run([&] {
                OocCloud tmpCloud;

                if (useRust) {
                    // Streaming decided above, with the same rule, so the
                    // progress labels below stay right for either importer.
                    ok = RustImporter::importFile(chosen, dest, params, src.storeSourceIndex,
                        useStreaming ? RustImporter::Mode::Streaming
                                     : RustImporter::Mode::InMemory,
                        [&](int64_t done, int64_t total) {
                            rustProgress.onProgress(done, total);
                            return !cancelRust.load();
                        }, nullptr, nullptr, &err,
                        [&](const QString& p) { rustProgress.onPhase(p); });
                } else if (useStreaming) {
                    // Single-pass streaming build: bins into sector temp files,
                    // then builds each sector in-memory.
                    auto readerFn = [&](OocCloud::BatchCb cb, QString* e) {
                        return CloudReader::read(chosen, src,
                            [&](PointSet&& batch, int64_t total) {
                                if (total > 0) totalPts.store(total);
                                readPts.fetch_add(static_cast<int64_t>(batch.size()));
                                cb(std::move(batch), total);
                            }, e);
                    };
                    ok = tmpCloud.buildStreaming(dest, bbox.bmin, bbox.bmax,
                                                readerFn, &err, params, src,
                                                CloudReader::pointDecoder(chosen, src),
                                                CloudReader::prescan(chosen, src));
                } else {
                    // In-memory build: accumulate all points, then sort octree.
                    PointSet allPts;
                    allPts.stride = src.attrRecordStride();
                    if (bbox.estimatedPoints > 0)
                        allPts.reserve(static_cast<size_t>(bbox.estimatedPoints));

                    ok = CloudReader::read(chosen, src,
                        [&](PointSet&& batch, int64_t total) {
                            if (total > 0) totalPts.store(total);
                            readPts.fetch_add(static_cast<int64_t>(batch.size()));
                            allPts.xyz.insert(allPts.xyz.end(),
                                batch.xyz.begin(), batch.xyz.end());
                            if (allPts.stride)
                                allPts.attr.insert(allPts.attr.end(),
                                    batch.attr.begin(), batch.attr.end());
                        }, &err);

                    if (ok && !allPts.empty()) {
                        inBuildPhase.store(true);
                        ok = tmpCloud.build(dest, std::move(allPts), params, src);
                        if (!ok) err = "OocCloud::build() failed";
                    }
                }
            });

            while (fut.isRunning()) {
                QApplication::processEvents(QEventLoop::AllEvents, 30);
                // Cancelling is a request the worker honours when it next
                // checks; the dialog stays up, animated, saying so, meanwhile.
                if (dlg.wasCanceled()) cancelRust.store(true);
                if (useRust) {
                    rustProgress.update(dlg);
                } else if (inBuildPhase.load()) {
                    dlg.setLabelText("Building octree…");
                } else {
                    dlg.setLabelText(useStreaming ? "Streaming & building…" : "Reading points…");
                }
                if (useRust) { /* update() above set both bars */ }
                else if (inBuildPhase.load()) dlg.setValue(-1);   // no percentage here
                else dlg.setProgress(readPts.load(), totalPts.load());
            }
            fut.waitForFinished();
            if (dlg.wasCanceled()) return;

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

QString chooseImportDestination(QWidget* parent, const QString& source)
{
    const QFileInfo info(source);
    const QString dir = QFileDialog::getExistingDirectory(
        parent, "Select destination directory", info.absolutePath());
    if (dir.isEmpty()) return {};
    const QString dest = QDir(dir).filePath(info.completeBaseName() + ".ooc");
    if (QFileInfo::exists(dest) && info.canonicalFilePath() == QFileInfo(dest).canonicalFilePath()) {
        QMessageBox::warning(parent, "Destination", "The output cannot be the source file.");
        return {};
    }
    return dest;
}

bool MainWindow::prepareMergeMasks(const QStringList& files)
{
    if (!pointMask_) return true;
    const QString current = QFileInfo(cloudPath_).canonicalFilePath();
    for (const QString& file : files) {
        if (!current.isEmpty() && QFileInfo(file).canonicalFilePath() == current) {
            if (!pointMask_->waitForSave()) {
                QMessageBox::critical(this, "Merge error", "Cannot save the current cloud's mask.");
                return false;
            }
            break;
        }
    }
    return true;
}

bool checkNewCloudSidecars(QWidget* parent, const QString& destination)
{
    for (const char* suffix : {".ooc1mask", ".ooc1sources", ".ooc1stats", ".dens"}) {
        if (QFileInfo::exists(destination + suffix)) {
            QMessageBox::warning(parent, "Destination",
                "The destination has existing sidecar files. Choose another directory "
                "to avoid applying old metadata to the new cloud.");
            return false;
        }
    }
    return true;
}

// ── onMergeFiles ──────────────────────────────────────────────────────────────
//   Several .las / .e57 files → one multi-source .ooc, so they can be viewed
//   together while every point keeps track of the file it came from (Color
//   by → Source file; File → Export writes one source back). Rust importer
//   only: the merge lives in rust/ooc_import/src/merge.rs.
QString mergeCloudsWithDialogs(QWidget* parent, const QStringList& chosen)
{
    if (!RustImporter::compiledIn()) {
        QMessageBox::warning(parent, "Merge", "This build has no Rust importer.");
        return {};
    }
    const bool oocMerge = QFileInfo(chosen.first()).suffix().compare("ooc", Qt::CaseInsensitive) == 0;
    for (const QString& c : chosen) {
        const bool isOoc = QFileInfo(c).suffix().compare("ooc", Qt::CaseInsensitive) == 0;
        if ((oocMerge && !isOoc) || (!oocMerge && !RustImporter::handles(c))) {
            QMessageBox::warning(parent, "Merge",
                QString("Select either .ooc files only or .las/.e57 files only; %1 does not match.")
                    .arg(QFileInfo(c).fileName()));
            return {};
        }
    }

    const QFileInfo first(chosen.first());
    const QString dir = QFileDialog::getExistingDirectory(
        parent, "Select destination directory for the merge", first.absolutePath());
    if (dir.isEmpty()) return {};
    const QString dest = QDir(dir).filePath(first.completeBaseName() + "_merged.ooc");
    for (const QString& c : chosen) {
        if (QFileInfo(c).canonicalFilePath() == QFileInfo(dest).canonicalFilePath()
            && QFileInfo(dest).exists()) {
            QMessageBox::warning(parent, "Merge", "The output cannot be one of the sources.");
            return {};
        }
    }
    if (QFileInfo::exists(dest) &&
        QMessageBox::question(parent, "Replace existing file?",
            QString("%1 already exists. Replace it?").arg(dest),
            QMessageBox::Yes | QMessageBox::No, QMessageBox::No) != QMessageBox::Yes)
        return {};
    if (!checkNewCloudSidecars(parent, dest)) return {};

    if (oocMerge) {
        for (const QString& c : chosen) {
            if (QFileInfo::exists(c + ".ooc1sources")) {
                if (QMessageBox::warning(parent, "Merge",
                    "Source visibility, colours and locks from source-state sidecars "
                    "will not be copied. Continue?",
                    QMessageBox::Yes | QMessageBox::No, QMessageBox::No) != QMessageBox::Yes)
                    return {};
                break;
            }
        }
    }

    // Probing N files (E57 XML and images in each) can take a while: off the
    // UI thread, behind the "working" animation.
    RustImporter::MergeProbe mp;
    QString probeErr;
    bool probeOk = false;
    FlowStage probeStage;
    runWithFlow(parent, QString("Merging %1 files").arg(chosen.size()),
                "Reading file headers…", [&] {
        probeStage.total = static_cast<int>(chosen.size());
        probeOk = RustImporter::probeMerge(chosen, false, mp, &probeErr,
            [&](int done, int) { probeStage.done = done; });
    }, 150, &probeStage, kProbeShare);
    if (!probeOk) {
        QMessageBox::critical(parent, "Merge error", probeErr);
        return {};
    }

    OocBuildParams params;
    OocSourceInfo combined = mp.combined;
    if (!askOocBuildParams(parent, params, combined, mp.estimatedPoints, oocMerge)) return {};

    const uint32_t bytesPerPoint =
        static_cast<uint32_t>(sizeof(Point3f)) + combined.attrRecordStride() + (oocMerge ? 8u : 0u);
    BboxInfo total;
    total.valid           = true;
    total.estimatedPoints = mp.estimatedPoints;
    const bool useStreaming = CloudReader::shouldUseStreaming(total, bytesPerPoint);

    FlowProgressDialog dlg(QString("Merging %1 files").arg(chosen.size()), parent);
    dlg.setLabelText("Reading file headers…");
    dlg.setValue(-1);
    dlg.setWindowModality(parent ? Qt::WindowModal : Qt::ApplicationModal);
    dlg.show();
    QApplication::processEvents();

    ImportProgress       progress(kProbeShare);
    std::atomic<bool>    cancel{false};
    QString err;
    bool ok = false;
    QFuture<void> fut = QtConcurrent::run([&] {
        ok = RustImporter::mergeFiles(chosen, dest, params, combined.storeSourceIndex,
            useStreaming ? RustImporter::Mode::Streaming : RustImporter::Mode::InMemory,
            [&](int64_t d, int64_t t) {
                progress.onProgress(d, t);
                return !cancel.load();
            }, nullptr, nullptr, &err,
            [&](const QString& p) { progress.onPhase(p); });
    });
    while (fut.isRunning()) {
        QApplication::processEvents(QEventLoop::AllEvents, 30);
        if (dlg.wasCanceled()) cancel.store(true);
        progress.update(dlg);
    }
    fut.waitForFinished();
    if (dlg.wasCanceled()) return {};
    if (!ok) {
        QMessageBox::critical(parent, "Merge error", err.isEmpty() ? "Unknown error" : err);
        return {};
    }
    dlg.setValue(100);
    return dest;
}

void MainWindow::onMergeFiles()
{
    if (!RustImporter::compiledIn()) {
        QMessageBox::warning(this, "Merge", "This build has no Rust importer.");
        return;
    }
    const QStringList chosen = QFileDialog::getOpenFileNames(
        this, "Select the point clouds to merge (⌘-click or Shift-click for several)", {},
        "Point clouds (*.las *.e57 *.ooc);;OOC (*.ooc);;LAS (*.las);;E57 (*.e57)");
    if (chosen.isEmpty()) return;
    if (chosen.size() == 1) {
        auto btn = QMessageBox::question(this, "Merge",
            "Only one file selected. Import it as a merged file anyway?\n"
            "(File → Open imports a single file normally.)");
        if (btn != QMessageBox::Yes) return;
    }
    if (!prepareMergeMasks(chosen)) return;
    const QString dest = mergeCloudsWithDialogs(this, chosen);
    if (!dest.isEmpty()) openCloud(dest);
}

// ── onAppendData ──────────────────────────────────────────────────────────────
//   Adds point clouds that are already registered — in the open cloud's
//   coordinate system — to the open .ooc: the points go into the existing
//   octree and only the nodes that change are rewritten (Rust importer,
//   rust/ooc_import/src/append.rs). The cloud is reopened afterwards: node
//   indices and payloads change, and the importer has carried the hidden
//   points and labels (.ooc1mask) over to the new layout.
void MainWindow::onAppendData()
{
    if (!RustImporter::compiledIn()) {
        QMessageBox::warning(this, "Add data", "This build has no Rust importer.");
        return;
    }
    auto* ooc = cloud_ ? dynamic_cast<OocCloud*>(cloud_.get()) : nullptr;
    if (!ooc || QFileInfo(cloudPath_).suffix().toLower() != "ooc") {
        QMessageBox::information(this, "Add data",
            "Open an .ooc cloud first: the data is added to the cloud that is open.");
        return;
    }
    const QStringList chosen = QFileDialog::getOpenFileNames(
        this, QString("Files to add to %1 (already registered)").arg(QFileInfo(cloudPath_).fileName()),
        QFileInfo(cloudPath_).path(),
        "Point clouds (*.las *.e57 *.ooc);;LAS (*.las);;E57 (*.e57);;OOC octree (*.ooc)");
    if (chosen.isEmpty()) return;
    for (const QString& c : chosen) {
        if (!RustImporter::appendHandles(c)) {
            QMessageBox::warning(this, "Add data",
                QString("%1: only .las, .e57 and .ooc files can be added.").arg(QFileInfo(c).fileName()));
            return;
        }
        if (QFileInfo(c).absoluteFilePath() == QFileInfo(cloudPath_).absoluteFilePath()) {
            QMessageBox::warning(this, "Add data", "A cloud cannot be added to itself.");
            return;
        }
    }

    QMessageBox ask(QMessageBox::Question, "Add data",
        QString("Add %1 file(s) to %2?\n\n"
                "The points are inserted as they are, without registration or "
                "reprojection: they must already be in this cloud's coordinate system.")
            .arg(chosen.size()).arg(QFileInfo(cloudPath_).fileName()),
        QMessageBox::Cancel, this);
    QPushButton* inPlace = ask.addButton("Update this cloud", QMessageBox::AcceptRole);
    QPushButton* saveAs  = ask.addButton("Save as a new file…", QMessageBox::ActionRole);
    ask.setDefaultButton(inPlace);
    ask.exec();
    QString output;   // empty = update in place
    if (ask.clickedButton() == saveAs) {
        const QFileInfo cur(cloudPath_);
        output = QFileDialog::getSaveFileName(this, "Save the extended cloud as",
            cur.path() + "/" + cur.completeBaseName() + "_extended.ooc", "OOC octree (*.ooc)");
        if (output.isEmpty()) return;
        if (QFileInfo(output).suffix().toLower() != "ooc") output += ".ooc";
        if (QFileInfo(output).absoluteFilePath() == cur.absoluteFilePath()) output.clear();
    } else if (ask.clickedButton() != inPlace) {
        return;
    }

    // The importer rewrites the mask sidecar for the new layout: nothing may
    // still be writing the old one.
    if (pointMask_) pointMask_->waitForSave();

    const QString target = cloudPath_;
    FlowProgressDialog dlg(QString("Adding %1 file(s)").arg(chosen.size()), this);
    dlg.setLabelText("Reading the cloud's index…");
    dlg.setValue(-1);
    dlg.setWindowModality(Qt::WindowModal);
    dlg.show();
    QApplication::processEvents();

    ImportProgress            progress;
    std::atomic<bool>         cancel{false};
    QString                   err;
    RustImporter::AppendResult res;
    bool ok = false;
    QFuture<void> fut = QtConcurrent::run([&] {
        ok = RustImporter::appendFiles(target, chosen, output,
            [&](int64_t d, int64_t t) {
                progress.onProgress(d, t);
                return !cancel.load();
            }, &res, &err,
            [&](const QString& p) { progress.onPhase(p); });
    });
    while (fut.isRunning()) {
        QApplication::processEvents(QEventLoop::AllEvents, 30);
        if (dlg.wasCanceled()) cancel.store(true);
        progress.update(dlg);
    }
    fut.waitForFinished();
    if (dlg.wasCanceled() && !ok) return;     // nothing was changed
    if (!ok) {
        QMessageBox::critical(this, "Add data", err.isEmpty() ? "Unknown error" : err);
        return;
    }
    dlg.setValue(100);
    dlg.close();

    openCloud(output.isEmpty() ? target : output);
    updateStatus(QString("  ＋ %1 points added → %2 points, %3 sources (%4 of the existing nodes rewritten)")
                     .arg(res.pointsAdded).arg(res.pointsTotal).arg(res.sourcesTotal)
                     .arg(res.nodesRewritten));
}

// ── onOptimizeFile ────────────────────────────────────────────────────────────
//   Updates (adding or aligning data) leave old node payloads in the file that
//   no node refers to any more. This first measures what removing them would
//   give — the exact plan of the compaction, nothing written — and, when there
//   is something worth removing and the user agrees, compacts the file in
//   place (rust/ooc_import/src/compact.rs: clone, compact, rename).
//   Node indices and point order stay as they are, so the sidecars remain
//   valid untouched: .ooc1mask (hidden points, labels), .ooc1sources (source
//   colours, visibility, locks), .dens (per node). .ooc1stats is keyed on the
//   file's size and mtime and is re-keyed. The cloud is reopened afterwards
//   (the file was replaced) with the same view.
void MainWindow::onOptimizeFile()
{
    const QString title = "Optimize file size";
    // Test aid: OOC_OPTIMIZE_SELFTEST=<prefix> saves every message box as
    // <prefix>-N.png and answers it with its accept button (the optimization
    // goes ahead), then quits.
    const QString selftest = qEnvironmentVariable("OOC_OPTIMIZE_SELFTEST");
    int shot = 0;
    const auto run = [&](QMessageBox& box, QAbstractButton* accept) {
        if (selftest.isEmpty()) { box.exec(); return; }
        box.show();
        for (int k = 0; k < 10; ++k) QApplication::processEvents(QEventLoop::AllEvents, 20);
        box.grab().save(QString("%1-%2.png").arg(selftest).arg(++shot));
        if (accept) accept->click(); else box.close();
    };
    const auto tell = [&](QMessageBox::Icon icon, const QString& text) {
        QMessageBox box(icon, title, text, QMessageBox::Ok, this);
        run(box, nullptr);
    };
    if (!RustImporter::compiledIn()) {
        QMessageBox::warning(this, title, "This build has no Rust importer.");
        return;
    }
    auto* ooc = cloud_ ? dynamic_cast<OocCloud*>(cloud_.get()) : nullptr;
    if (!ooc || QFileInfo(cloudPath_).suffix().toLower() != "ooc") {
        QMessageBox::information(this, title, "Open an .ooc cloud first: the open cloud is the one checked.");
        return;
    }
    const QString path = cloudPath_;
    const QString name = QFileInfo(path).fileName();
    const QLocale loc;
    const auto size = [&loc](uint64_t b) { return loc.formattedDataSize(static_cast<qint64>(b)); };

    // ── Analysis: reads the tables only ─────────────────────────────────────
    RustImporter::CompactResult an;
    QString err;
    bool ok = false;
    {
        QApplication::setOverrideCursor(Qt::WaitCursor);
        QFuture<void> fut = QtConcurrent::run([&] { ok = RustImporter::compactFile(path, true, &an, &err); });
        while (fut.isRunning()) QApplication::processEvents(QEventLoop::ExcludeUserInputEvents, 30);
        fut.waitForFinished();
        QApplication::restoreOverrideCursor();
    }
    if (!ok) {
        tell(QMessageBox::Critical, err.isEmpty() ? "Unknown error" : err);
        return;
    }
    if (an.version != 3) {
        tell(QMessageBox::Information,
            QString("%1 is in an older version of the format (v%2), which cannot be optimized in place.\n\n"
                    "Import the original data again to get a current .ooc file.").arg(name).arg(an.version));
        return;
    }
    const uint64_t saved = an.saved();
    if (saved == 0) {
        tell(QMessageBox::Information,
            QString("%1 (%2) is already as small as it can be: there is no obsolete data to remove.")
                .arg(name, size(an.bytesBefore)));
        return;
    }

    // Worth it: at least 1% of the file or 64 MB. Below that the file has no
    // obsolete data to speak of — only small gaps, which compaction closes
    // by moving a lot of data for a few bytes.
    const bool worth = saved >= an.bytesBefore / 100 || saved >= (uint64_t(64) << 20);
    const double pct = 100.0 * double(saved) / double(an.bytesBefore);
    QString text = worth
        ? QString("%1 can be made smaller: %2 of obsolete data, left behind when data was added, "
                  "can be removed.\n\n%3 → %4 (−%5%). About %6 of data will be moved inside the file.")
        : QString("%1 has no obsolete data worth removing: only %2 of small gaps.\n\n"
                  "%3 → %4 (−%5%), but about %6 of data would have to be moved for it.");
    text = text.arg(name, size(saved), size(an.bytesBefore), size(an.bytesAfter))
               .arg(pct, 0, 'f', pct < 1 ? 2 : 1).arg(size(an.movedBytes));
    text += "\n\nHidden points, labels, source settings and the other sidecar files stay valid "
            "and are kept: no point changes, only where the data sits in the file.";
#ifdef HAVE_ONNXRUNTIME
    if (!kpconvRuns_.empty())
        text += "\n\nThe AI classification runs listed in the panel exist only in this session: "
                "they are cleared when the cloud is reopened after the optimization.";
#endif

    QMessageBox ask(worth ? QMessageBox::Question : QMessageBox::Information, title, text,
                    QMessageBox::Cancel, this);
    QPushButton* go = ask.addButton(worth ? "Optimize" : "Optimize anyway", QMessageBox::AcceptRole);
    if (worth) ask.setDefaultButton(go);
    else       ask.setDefaultButton(QMessageBox::Cancel);
    run(ask, go);
    if (ask.clickedButton() != go) return;

    // ── Disk space: the file is cloned first (free on a copy-on-write file
    //    system, a full copy elsewhere), then the moved data is rewritten.
    {
        const QStorageInfo vol(QFileInfo(path).absolutePath());
        const QString fs = QString::fromUtf8(vol.fileSystemType()).toLower();
        const bool cow = fs.contains("apfs") || fs.contains("btrfs") || fs.contains("xfs");
        const uint64_t need = cow ? an.movedBytes : an.bytesBefore;
        const qint64 free = vol.bytesAvailable();
        if (vol.isValid() && free >= 0 && uint64_t(free) < need) {
            tell(QMessageBox::Warning,
                QString("Not enough free disk space: about %1 are needed while the file is rewritten, "
                        "%2 are free on %3.").arg(size(need), size(uint64_t(free)), vol.displayName()));
            return;
        }
    }

    // ── Compaction ──────────────────────────────────────────────────────────
    if (pointMask_) pointMask_->waitForSave();
    const QFileInfo before(path);
    const uint64_t oldSize  = static_cast<uint64_t>(before.size());
    const int64_t  oldMtime = before.lastModified().toMSecsSinceEpoch();
    CameraState cam{};
    {
        auto* c = renderer_->GetActiveCamera();
        c->GetPosition(cam.pos);
        c->GetFocalPoint(cam.focal);
        c->GetViewUp(cam.viewUp);
    }

    FlowProgressDialog dlg(title, this);
    dlg.setLabelText(QString("Removing obsolete data from %1…").arg(name));
    dlg.setValue(-1);
    dlg.setCancelEnabled(false);   // the copy is not interruptible; it is atomic
    dlg.setWindowModality(Qt::WindowModal);
    dlg.show();
    QApplication::processEvents();

    RustImporter::CompactResult res;
    ok = false;
    err.clear();
    QFuture<void> fut = QtConcurrent::run([&] { ok = RustImporter::compactFile(path, false, &res, &err); });
    while (fut.isRunning()) QApplication::processEvents(QEventLoop::AllEvents, 30);
    fut.waitForFinished();
    dlg.close();
    if (!ok) {
        tell(QMessageBox::Critical,
            (err.isEmpty() ? QString("Unknown error") : err) + "\n\nThe file was not changed.");
        return;
    }
    if (res.saved() == 0) {
        updateStatus("  ✓ " + name + ": nothing to remove");
        return;
    }
    CloudStats::rekeySidecar(path, oldSize, oldMtime);

    // The file was replaced: reopen it, at the same view (same coordinates).
    openCloud(path);
    if (cloud_ && lodMgr_) {
        auto* c = renderer_->GetActiveCamera();
        c->SetPosition(cam.pos);
        c->SetFocalPoint(cam.focal);
        c->SetViewUp(cam.viewUp);
        renderer_->ResetCameraClippingRange();
        lodMgr_->updateScene();
        renderWin_->Render();
    }
    const QString done = QString("%1 optimized: %2 → %3 (%4 freed)")
                             .arg(name, size(res.bytesBefore), size(res.bytesAfter), size(res.saved()));
    updateStatus("  🗜 " + done);
    if (!selftest.isEmpty()) {
        qInfo().noquote() << "optimize selftest:" << done
                          << "| mask points hidden:" << (pointMask_ ? !pointMask_->isEmpty() : false);
        tell(QMessageBox::Information, done);
    }
}

// ── onImportAlign ─────────────────────────────────────────────────────────────
//   Unregistered data: imported to a temporary .ooc next to the cloud (so it
//   can be viewed with the same LOD machinery, however large), aligned in
//   AlignDialog (pairs of homologous points, then G-ICP), and inserted with
//   the resulting rigid transformation — the archived LAS records / E57 poses
//   follow it, so an export gives the aligned data. Several LAS/E57 files are
//   merged first and aligned as one rigid block (they must be registered to
//   each other).
void MainWindow::onImportAlign()
{
    const QString title = "Import and align";
    if (!RustImporter::compiledIn()) {
        QMessageBox::warning(this, title, "This build has no Rust importer.");
        return;
    }
    auto* ooc = cloud_ ? dynamic_cast<OocCloud*>(cloud_.get()) : nullptr;
    if (!ooc || QFileInfo(cloudPath_).suffix().toLower() != "ooc") {
        QMessageBox::information(this, title,
            "Open an .ooc cloud first: the data is aligned to the cloud that is open and added to it.");
        return;
    }
    const QStringList chosen = QFileDialog::getOpenFileNames(
        this, QString("Data to align to %1").arg(QFileInfo(cloudPath_).fileName()),
        QFileInfo(cloudPath_).path(),
        "Point clouds (*.las *.e57 *.ooc);;LAS (*.las);;E57 (*.e57);;OOC octree (*.ooc)");
    if (chosen.isEmpty()) return;
    bool anyOoc = false;
    for (const QString& c : chosen) {
        if (!RustImporter::appendHandles(c)) {
            QMessageBox::warning(this, title,
                QString("%1: only .las, .e57 and .ooc files can be aligned.").arg(QFileInfo(c).fileName()));
            return;
        }
        if (QFileInfo(c).absoluteFilePath() == QFileInfo(cloudPath_).absoluteFilePath()) {
            QMessageBox::warning(this, title, "A cloud cannot be aligned to itself.");
            return;
        }
        anyOoc |= QFileInfo(c).suffix().toLower() == "ooc";
    }
    if (anyOoc && chosen.size() > 1) {
        QMessageBox::warning(this, title, "Choose one .ooc file, or one or more .las / .e57 files.");
        return;
    }

    // ── The data as an .ooc (temporary unless it already is one) ─────────────
    const QFileInfo cur(cloudPath_);
    QString movPath = chosen.first();
    QString tempPath;
    struct TempGuard {
        QString path;
        ~TempGuard() {
            if (path.isEmpty()) return;
            QFile::remove(path);
            for (const char* s : { ".ooc1mask", ".ooc1stats", ".dens", ".ooc1sources" }) QFile::remove(path + s);
        }
    } guard;
    if (!anyOoc) {
        tempPath = cur.path() + "/." + cur.completeBaseName() + QString(".align-%1.ooc").arg(QCoreApplication::applicationPid());
        guard.path = tempPath;
        FlowProgressDialog dlg(chosen.size() == 1 ? QString("Reading %1").arg(QFileInfo(chosen.first()).fileName())
                                                  : QString("Reading %1 files").arg(chosen.size()), this);
        dlg.setLabelText("Reading the data to align…");
        dlg.setValue(-1);
        dlg.setWindowModality(Qt::WindowModal);
        dlg.show();
        QApplication::processEvents();
        ImportProgress progress;
        std::atomic<bool> cancel{false};
        QString err;
        bool ok = false;
        const bool keepIndex = ooc->hasSourceIndex();
        QFuture<void> fut = QtConcurrent::run([&] {
            auto prog = [&](int64_t d, int64_t t) { progress.onProgress(d, t); return !cancel.load(); };
            auto phase = [&](const QString& p) { progress.onPhase(p); };
            ok = chosen.size() == 1
                ? RustImporter::importFile(chosen.first(), tempPath, OocBuildParams{}, keepIndex,
                                           RustImporter::Mode::Auto, prog, nullptr, nullptr, &err, phase)
                : RustImporter::mergeFiles(chosen, tempPath, OocBuildParams{}, keepIndex,
                                           RustImporter::Mode::Auto, prog, nullptr, nullptr, &err, phase);
        });
        while (fut.isRunning()) {
            QApplication::processEvents(QEventLoop::AllEvents, 30);
            if (dlg.wasCanceled()) cancel.store(true);
            progress.update(dlg);
        }
        fut.waitForFinished();
        if (dlg.wasCanceled() && !ok) return;
        if (!ok) {
            QMessageBox::critical(this, title, err.isEmpty() ? "Unknown error" : err);
            return;
        }
        dlg.close();
        movPath = tempPath;
    }

    // ── Disk space, before any work is asked of the user ─────────────────────
    //   Data that does not fit in memory is inserted out of core, through
    //   temporary files next to the cloud of up to about twice its size; the
    //   cloud then grows by about its size. Updating in place clones the cloud
    //   first, which costs nothing on a copy-on-write file system (APFS, Btrfs,
    //   XFS) and a full copy elsewhere.
    {
        const QStorageInfo vol(cur.absolutePath());
        const QString fs = QString::fromUtf8(vol.fileSystemType()).toLower();
        const bool cow = fs.contains("apfs") || fs.contains("btrfs") || fs.contains("xfs");
        const qint64 data = QFileInfo(movPath).size();
        const qint64 need = 3 * data + (cow ? 0 : cur.size());
        const qint64 free = vol.bytesAvailable();
        if (vol.isValid() && free >= 0 && free < need) {
            const auto gb = [](qint64 b) { return QString::number(double(b) / (1 << 30), 'f', 1); };
            QMessageBox box(QMessageBox::Warning, title,
                QString("There may not be enough free disk space to add this data: about %1 GB are needed "
                        "(temporary files and the larger cloud), %2 GB are free on %3.\n\n"
                        "Free some space first, or align now and save the matrix to apply it later.")
                    .arg(gb(need), gb(free), vol.displayName()),
                QMessageBox::Cancel, this);
            QPushButton* go = box.addButton("Align anyway", QMessageBox::AcceptRole);
            box.setDefaultButton(QMessageBox::Cancel);
            box.exec();
            if (box.clickedButton() != go) return;
        }
    }

    // ── Align ────────────────────────────────────────────────────────────────
    Rigid3d T;
    QString how;
    {
        QString openErr;
        std::unique_ptr<ICloudSource> mov = openCloudSource(movPath, &openErr);
        auto* movOoc = mov ? dynamic_cast<OocCloud*>(mov.get()) : nullptr;
        if (!movOoc) {
            QMessageBox::critical(this, title, QString("Cannot open the data to align: %1").arg(openErr));
            return;
        }
        double movOrigin[3];
        std::copy_n(movOoc->origin(), 3, movOrigin);
        const QString movName = chosen.size() == 1 ? QFileInfo(chosen.first()).fileName()
                                                   : QString("%1 files").arg(chosen.size());
        AlignDialog dlg(cloud_.get(), ooc->origin(), cur.fileName(), std::move(mov), movOrigin, movName, this);
        if (dlg.exec() != QDialog::Accepted) return;
        T = dlg.transform();
        how = dlg.summary();
    }   // the dialog and its view of the data are gone before the file is read again

    // ── Insert with the transformation ───────────────────────────────────────
    QMessageBox ask(QMessageBox::Question, title,
        QString("Add the aligned data to %1?").arg(cur.fileName()), QMessageBox::Cancel, this);
    QPushButton* inPlace = ask.addButton("Update this cloud", QMessageBox::AcceptRole);
    QPushButton* saveAs  = ask.addButton("Save as a new file…", QMessageBox::ActionRole);
    ask.setDefaultButton(inPlace);
    ask.exec();
    QString output;
    if (ask.clickedButton() == saveAs) {
        output = QFileDialog::getSaveFileName(this, "Save the extended cloud as",
            cur.path() + "/" + cur.completeBaseName() + "_extended.ooc", "OOC octree (*.ooc)");
        if (output.isEmpty()) return;
        if (QFileInfo(output).suffix().toLower() != "ooc") output += ".ooc";
        if (QFileInfo(output).absoluteFilePath() == cur.absoluteFilePath()) output.clear();
    } else if (ask.clickedButton() != inPlace) {
        return;
    }
    if (pointMask_) pointMask_->waitForSave();

    const QString target = cloudPath_;
    FlowProgressDialog dlg("Adding the aligned data", this);
    dlg.setLabelText("Reading the cloud's index…");
    dlg.setValue(-1);
    dlg.setWindowModality(Qt::WindowModal);
    dlg.show();
    QApplication::processEvents();
    ImportProgress progress;
    std::atomic<bool> cancel{false};
    QString err;
    RustImporter::AppendResult res;
    bool ok = false;
    const std::array<double, 16> m = T.toMatrix();
    QFuture<void> fut = QtConcurrent::run([&] {
        ok = RustImporter::appendFiles(target, { movPath }, output,
            [&](int64_t d, int64_t t) { progress.onProgress(d, t); return !cancel.load(); }, &res, &err,
            [&](const QString& p) { progress.onPhase(p); }, m.data());
    });
    while (fut.isRunning()) {
        QApplication::processEvents(QEventLoop::AllEvents, 30);
        if (dlg.wasCanceled()) cancel.store(true);
        progress.update(dlg);
    }
    fut.waitForFinished();
    if (!ok) {
        // The alignment is the user's work: it must survive a failed insert.
        dlg.close();
        QMessageBox box(QMessageBox::Critical, title,
            QString("%1\n\nThe cloud is unchanged. Save the alignment to apply it again later "
                    "(Load matrix… in the alignment window).")
                .arg(dlg.wasCanceled() ? QString("Cancelled.") : err.isEmpty() ? QString("Unknown error") : err),
            QMessageBox::Close, this);
        QPushButton* save = box.addButton("Save the alignment…", QMessageBox::AcceptRole);
        box.setDefaultButton(save);
        box.exec();
        if (box.clickedButton() == save) {
            const QString f = QFileDialog::getSaveFileName(this, "Save alignment matrix",
                cur.path() + "/" + QFileInfo(chosen.first()).completeBaseName() + "_alignment.txt", "Text (*.txt)");
            QFile out(f);
            if (!f.isEmpty() && (!out.open(QIODevice::WriteOnly | QIODevice::Truncate) || out.write(rigidToText(T).c_str()) < 0))
                QMessageBox::warning(this, title, QString("Cannot write %1").arg(f));
        }
        return;
    }
    dlg.setValue(100);
    dlg.close();
    openCloud(output.isEmpty() ? target : output);
    updateStatus(QString("  ＋ %1 aligned points added (%2) → %3 points, %4 sources")
                     .arg(res.pointsAdded).arg(how).arg(res.pointsTotal).arg(res.sourcesTotal));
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

    // A saved camera state is only meaningful for the cloud it was captured
    // against (fitCamera() below picks a new position from the new cloud's
    // bounding box) — drop the undo trail rather than let "Previous view"
    // jump back into the old cloud's coordinate space.
    viewHistory_.clear();
    if (prevViewBtn_) prevViewBtn_->setEnabled(false);

    // Stop all subsystems that hold raw cloud pointers.
    // Background lambdas may still be alive on the thread pool — drain them
    // BEFORE destroying cloud_ to avoid use-after-free.
    lodMgr_.reset();
    lassoSel_.reset();
    planeSel_.reset();
    neighborSearch_.reset();
    noiseFilter_.reset();
    tressDetector_.reset();
    pointMask_.reset();
    planePicking_ = false;
    if (planeBtn_) planeBtn_->setChecked(false);
    knnPicking_ = false;
    radiusPicking_ = false;
    tressPicking_ = false;
    if (knnBtn_)    knnBtn_->setChecked(false);
    if (radiusBtn_) radiusBtn_->setChecked(false);
    if (tressBtn_)  { tressBtn_->setChecked(false); tressBtn_->setEnabled(true); }
#ifdef HAVE_ONNXRUNTIME
    kpconvClassifier_.reset();
    kpconvRuns_.clear();
    if (kpconvTree_) kpconvTree_->clear();
    kpconvPicking_ = false;
    if (kpconvBtn_) { kpconvBtn_->setChecked(false); kpconvBtn_->setEnabled(true); }
#endif
    QThreadPool::globalInstance()->waitForDone();

    // waitForDone is critical before replacing cloud_: worker lambdas may still
    // dereference old cloud pointers until thread-pool jobs are drained.

    // Reset density state for the new cloud
    densityMap_.reset();
    if (densityBtn_)  densityBtn_->setChecked(false);
    if (densityScale_) densityScale_->setVisible(false);

    // Reload cloud metadata — backend picked from the file's own content.
    cloudPath_ = oocPath;
    QString openErr;
    cloud_ = openCloudSource(oocPath, &openErr);
    if (!cloud_) {
        QMessageBox::critical(this, "Load error",
            openErr.isEmpty() ? ("Cannot load: " + oocPath) : openErr);
        return;
    }
    qInfo() << "Backend:" << cloud_->backendName() << "—" << cloud_->formatDetails();

    // Recreate all subsystems for the new cloud
    lodMgr_   = std::make_unique<LodManager>(cloud_.get(), renderer_, this);
    refreshColorByMenu();   // enable the attribute fields THIS file carries
    refreshSourcePanel();
    // Il LodManager è nuovo: gli si ripropaga lo stato del toggle dell'overlay.
    if (octreeBoxBtn_ && octreeBoxBtn_->isChecked())
        lodMgr_->setShowNodeBoxes(true);
    lassoSel_ = std::make_unique<LassoSelector>(cloud_.get(), this);
    planeSel_ = std::make_unique<PlaneSelector>(cloud_.get(), this);
    neighborSearch_ = std::make_unique<NeighborSearch>(cloud_.get(), this);
    connect(lassoSel_.get(), &LassoSelector::selectionComplete,
            this,            &MainWindow::onSelectionComplete);
    connect(planeSel_.get(), &PlaneSelector::selectionComplete,
            this,            &MainWindow::onPlaneSelectionComplete);
    connect(neighborSearch_.get(), &NeighborSearch::queryComplete,
            this,                 &MainWindow::onNeighborQueryComplete);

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

    // ── TressDetector ────────────────────────────────────────────────────────
    tressDetector_ = std::make_unique<TressDetector>(cloud_.get(), this);
    connect(tressDetector_.get(), &TressDetector::detectionComplete,
            this,                 &MainWindow::onTressDetectionComplete);
    if (tressBtn_) tressBtn_->setEnabled(true);

#ifdef HAVE_ONNXRUNTIME
    // ── KPConv classifier ───────────────────────────────────────────────────
    {
        kpconvClassifier_ = std::make_unique<KPConvClassifier>(cloud_.get(), this);
        kpconvClassifier_->setStatsPath(cloudPath_);
        connect(kpconvClassifier_.get(), &KPConvClassifier::classificationComplete,
                this, &MainWindow::onKPConvClassificationComplete);
        connect(kpconvClassifier_.get(), &KPConvClassifier::modelLoaded,
                this, &MainWindow::onKPConvModelLoaded);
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
    // Camera reset guarantees first frame consistency when switching between
    // clouds with very different extents.
    fitCamera();
    lodMgr_->updateScene();
    renderWin_->Render();

    setWindowTitle("PointSilva Studio  —  " + QFileInfo(oocPath).fileName());
    updateStatus();
}
