#include "LodManager.h"
#include "CloudReader.h"
#include "ParallelFor.h"
#include <vtkRenderer.h>
#include <vtkCamera.h>
#include <vtkMath.h>
#include <vtkMatrix4x4.h>
#include <vtkRenderWindow.h>
#include <vtkPoints.h>
#include <vtkCellArray.h>
#include <vtkPolyData.h>
#include <vtkFloatArray.h>
#include <vtkIdTypeArray.h>
#include <vtkTypeInt32Array.h>
#include <vtkUnsignedCharArray.h>
#include <vtkPointData.h>
#include <vtkPolyDataMapper.h>
#include <vtkActor.h>
#include <vtkOpenGLActor.h>
#include <vtkObjectFactory.h>
#include <vtkInformation.h>
#include <vtkInformationVector.h>
#include <vtkInformationDoubleVectorKey.h>
#include <vtkInformationInformationVectorKey.h>
#include <vtkProperty.h>
#include <QtConcurrent/QtConcurrent>
#include <QFutureWatcher>
#include <QDebug>
#include <QThread>
#include <algorithm>
#include <atomic>
#include <climits>
#include <cmath>
#include <limits>
#include <numeric>
#include <queue>

// ── Quality / budget tunables ────────────────────────────────────────────────
//
//   Target on-screen point spacing is multiplied by this while the camera is
//   being dragged: 2 px of extra spacing means ~4x fewer points asked for,
//   which is what keeps a drag fluid. (It replaces the old SSE multiplier,
//   which acted on a node's projected DIAMETER rather than on point density.)
static constexpr float   kInteractSpacingMul = 2.0f;

// Distance bias γ used when the budget has to be shared out (see assignTakes).
//   γ = 0   every node gets the same FRACTION of its need, i.e. uniform
//           on-screen density — nearby nodes still get far more points in
//           absolute terms, because need grows as 1/d².
//   γ > 0   nearby nodes get more than their proportional share, so the
//           overshoot is paid mostly by the background.
//   γ = 1   aggressive: foreground stays dense, distance goes visibly sparse.
static constexpr float   kNearBias = 0.5f;

// Never thin a node below this many points (capped by what it owns / needs):
// a node that drops to a handful of points reads as a hole, and the cut is
// built precisely so that every part of the view keeps some coverage.
static constexpr uint32_t kMinTake = 64;

// Guard rail on the size of the LOD cut. The cut is no longer bounded by the
// point budget (it is built from geometry alone), so it needs its own ceiling
// for the pathological case of a camera sitting inside a very deep subtree.
// Typical cuts are a few thousand nodes: 8 k points per internal node against
// a 20 M budget is ~2500 nodes.
static constexpr int     kMaxCutNodes = 100'000;

// Relative quantisation of the per-node take used for change detection: a take
// is rounded down to a multiple of 1/N of itself. Coarser while dragging (1/2,
// i.e. a take must change by 50 % to force a rebuild) because a rotation moves
// every node's distance slightly on every single frame, and rebuilding for a
// density change nobody can see during a drag is pure stutter.
static constexpr uint32_t kTakeQuantStepsStill    = 8;   // ~12 %
static constexpr uint32_t kTakeQuantStepsInteract = 2;   // ~50 %

// Ceiling on the points the LOD cut may CONTAIN, as a multiple of the draw
// budget. A node is loaded and page-warmed WHOLE however few of its points end
// up drawn, so refining past what the budget could ever show costs I/O on every
// frame and buys nothing: assignTakes() would only thin those extra nodes to
// slivers. 4x leaves ample room for the thinning to pick from while keeping the
// per-frame working set bounded — which is what the old node-granular budget
// test used to do as a side effect.
static constexpr double  kCutAvailMul   = 4.0;
static constexpr int64_t kMinCutAvail   = 2'000'000;

// Minimum interval between two LOD re-evaluations while the camera is being
// dragged. VTK fires an InteractionEvent per mouse move — up to 120 a second on
// a trackpad — and each one used to re-pick the cut AND rebuild the whole
// vtkPolyData. Past a few hundred thousand points that cannot keep up, and the
// backlog is what the eye reads as stutter. Skipping an evaluation costs
// nothing visually: the frame is still rendered, just with the LOD picked a few
// milliseconds earlier — the points are in world space, so they do not lag the
// camera. 33 ms ≈ 30 LOD updates per second, well above what a moving image
// resolves.
static constexpr qint64  kInteractMinUpdateMs = 33;

// Max node loads in flight. This is a QUEUE DEPTH, not a thread count: node
// loads execute on nodeLoadPool_ (see the constructor), sized by
// ICloudSource::ioThreadCount() — deliberately more than the physical core
// count, since a page fault blocks its thread without spending CPU, but
// still far short of this cap. A deeper queue than the pool can run at once
// costs memory, not oversubscription.
//
// It must be deep enough to cover a whole frame's worth of missing tiles.
// enqueueLoad() drops everything past this cap and only retries on the NEXT
// updateScene(), which arrives one batch-timer tick later — so a shallow cap
// turns "fill in the missing tiles" into N sequential rounds. Measured on a
// 848 M-point cloud with the old cap of 16, settling a single camera move took
// 4-5 rounds (missing tiles went 49 → 33 → 17 → 1 → 0, exactly -16 per round),
// and for that whole time the not-yet-loaded areas were drawn as their coarse
// ancestor's subsample — visibly sparser tiles next to fully detailed ones.
// With mmap a node load is just a memcpy out of mapped pages, so queueing
// them deeply is cheap and the sparse-tile transient collapses to one round.
static constexpr int     kMaxConcurrent   = ICloudSource::kMaxLoadsInFlight;

// Bounds of the interval between two refreshes while tiles are streaming in
// (see onBatchTimeout): one display frame at best, a quarter of a second at
// worst — past that, progressive refinement stops reading as progressive.
static constexpr qint64  kBatchMinMs = 16;
static constexpr qint64  kBatchMaxMs = 250;

// ── What the viewer already knows, handed to VTK ─────────────────────────────
//
//   After every rebuild VTK asks two questions about the new geometry, and
//   answers each of them by scanning every point:
//
//     • the actor's bounds — for the frustum-coverage culler on each render and
//       for the interactor style's clipping-range reset. vtkPolyData derives
//       them by walking the cell array and looking up every point it references;
//     • the per-component range of the coordinate array — to decide whether the
//       vertex buffer needs a shift/scale to stay precise far from the origin.
//
//   On a 7 M-point still frame those two scans were over half of the time the
//   first render after a rebuild took. Both answers are available for free:
//   every drawn point lies inside the bounding box of its octree node, so the
//   union of the drawn nodes' boxes is a (slightly conservative) bound on both.

// The cloud's actor, with bounds supplied by LodManager instead of derived from
// the point data. Falls back to the stock behaviour until bounds are set.
class CloudActor : public vtkOpenGLActor
{
public:
    static CloudActor* New();
    vtkTypeMacro(CloudActor, vtkOpenGLActor)

    void SetKnownBounds(const double b[6]) {
        std::copy_n(b, 6, known_);
        haveKnown_ = true;
    }

    using Superclass::GetBounds;
    double* GetBounds() override {
        if (!haveKnown_) return Superclass::GetBounds();
        vtkMatrix4x4* m = this->GetUserMatrix();
        if (!m) {
            std::copy_n(known_, 6, this->Bounds);
            return this->Bounds;
        }
        // Placed by a matrix (alignment views): the box of the moved corners.
        for (int c = 0; c < 3; ++c) {
            this->Bounds[2 * c]     =  std::numeric_limits<double>::max();
            this->Bounds[2 * c + 1] = -std::numeric_limits<double>::max();
        }
        for (int k = 0; k < 8; ++k) {
            const double p[4] = { known_[(k & 1) ? 1 : 0], known_[(k & 2) ? 3 : 2], known_[(k & 4) ? 5 : 4], 1.0 };
            double q[4];
            m->MultiplyPoint(p, q);
            for (int c = 0; c < 3; ++c) {
                this->Bounds[2 * c]     = std::min(this->Bounds[2 * c],     q[c]);
                this->Bounds[2 * c + 1] = std::max(this->Bounds[2 * c + 1], q[c]);
            }
        }
        return this->Bounds;
    }

protected:
    CloudActor() = default;
    ~CloudActor() override = default;

private:
    double known_[6]  = { 0, 0, 0, 0, 0, 0 };
    bool   haveKnown_ = false;
};
vtkStandardNewMacro(CloudActor)

// Records `ranges` (min,max per component) as the array's cached component
// ranges, which is where vtkDataArray::GetRange() looks before computing them.
// VTK drops this cache whenever the array is modified, so this must come after
// the array's last change. Purely a hint: a VTK that does not consult the cache
// simply computes the ranges itself, as it did before.
static void seedComponentRanges(vtkDataArray* a, const double* ranges)
{
    const int nc = a->GetNumberOfComponents();
    vtkNew<vtkInformationVector> per;
    per->SetNumberOfInformationObjects(nc);
    for (int c = 0; c < nc; ++c)
        per->GetInformationObject(c)->Set(vtkDataArray::COMPONENT_RANGE(), ranges + 2 * c, 2);
    a->GetInformation()->Set(vtkDataArray::PER_COMPONENT(), per);
}

// ── warmPages ────────────────────────────────────────────────────────────────
//   Faults a node's mapped payload into RAM by touching it, without copying it
//   anywhere. This is what "loading a node" means in the zero-copy regime: the
//   bytes are already in the right layout inside the mapping, so the only work
//   left is making sure the UI thread will not hit a page fault when it reads
//   them a moment later.
//
//   4 KiB is a deliberate under-estimate of the page size (16 KiB on Apple
//   silicon, 4 KiB on x86): touching more often than necessary costs a few
//   extra reads of already-resident memory, touching less often would leave
//   gaps that fault on the UI thread — the failure this exists to prevent.
//
//   `volatile` on the accumulator is load-bearing: without it the compiler is
//   free to delete the whole loop, since nothing observable depends on it.
static void warmBytes(const void* data, size_t bytes)
{
    if (!data || bytes == 0) return;
    const char* base = static_cast<const char*>(data);
    volatile char sink = 0;
    for (size_t off = 0; off < bytes; off += 4096) sink ^= base[off];
    sink ^= base[bytes - 1];       // last partial page
    (void)sink;
}

static void warmPages(const Point3f* pts, uint32_t count)
{
    warmBytes(pts, static_cast<size_t>(count) * sizeof(Point3f));
}

// ── Still-mode point budget: sizing ─────────────────────────────────────────
//   Bounds for both the user-configurable value and the RAM-derived default.
static constexpr int64_t kMinStillBudget      = 2'000'000;
static constexpr int64_t kMaxStillBudget      = 100'000'000;
static constexpr int64_t kFallbackStillBudget = 5'000'000;  // used if the OS memory query fails
// Fraction of *available* (not total) RAM devoted to the rendered point
// budget. Left generous headroom for the OS, other apps, and the GPU driver's
// own copy of the buffers.
//
// It used to also have to cover LodManager's node cache growing unboundedly as
// the user pans. That is now true only in the non-mmap fallback regime: with a
// mapping, node payloads are read in place and the resident set is the OS page
// cache, which the kernel reclaims on its own. The fraction is left as it was
// because the fallback still exists and the headroom was never tight.
static constexpr double  kStillBudgetMemFraction   = 0.15;
// Rough worst-case bytes per rendered point: 3 floats (coords) + 3 uchar
// (colour) + 1 vtkIdType (cell connectivity) ≈ 23 B, plus — in the fallback
// regime only — the raw Point3f copy held per cached node (16 B), and some
// slack for STL/VTK overhead.
static constexpr int64_t kBytesPerRenderedPoint    = 48;

int64_t LodManager::suggestStillBudget()
{
    const int64_t availMem = CloudReader::availableSystemMemoryBytes();
    if (availMem <= 0) return kFallbackStillBudget;

    const int64_t fromRam = static_cast<int64_t>(
        (static_cast<double>(availMem) * kStillBudgetMemFraction) / kBytesPerRenderedPoint);
    return std::clamp(fromRam, kMinStillBudget, kMaxStillBudget);
}

int64_t LodManager::interactBudgetFor(int64_t stillBudget)
{
    // Kept a fixed fraction of the still budget, but capped low so dragging
    // stays smooth even on a machine whose still budget is raised very high.
    return std::clamp<int64_t>(stillBudget / 10, 300'000, 1'000'000);
}

void LodManager::setStillBudget(int64_t pts)
{
    stillBudget_    = std::clamp(pts, kMinStillBudget, kMaxStillBudget);
    interactBudget_ = interactBudgetFor(stillBudget_);
    lastSignature_.clear();
}

// ── Construction / destruction ───────────────────────────────────────────────

LodManager::LodManager(ICloudSource* cloud, vtkRenderer* renderer, QObject* parent)
    : QObject(parent), cloud_(cloud), renderer_(renderer)
{
    // See nodeLoadPool_'s declaration and ICloudSource::ioThreadCount() for
    // why node loads get their own, deliberately oversubscribed pool instead
    // of QThreadPool::globalInstance().
    nodeLoadPool_.setMaxThreadCount(ICloudSource::ioThreadCount());

    // rebuildCloud()'s helpers: the UI thread takes part in the fill itself,
    // so one worker per remaining core. Threads are kept alive between frames
    // (a rebuild can follow the previous one within milliseconds).
    fillPool_.setMaxThreadCount(std::max(1, QThread::idealThreadCount() - 1));
    fillPool_.setExpiryTimeout(-1);

    nodeState_.assign(static_cast<size_t>(cloud_->nodeCount()), uint8_t{kUnresolved});
    takeScratch_.assign(static_cast<size_t>(cloud_->nodeCount()), 0u);
    srcRuns_.resize(static_cast<size_t>(cloud_->nodeCount()));
    for (auto& c : srcPalette_) c = { 128, 128, 128 };

    // Decided once: a backend either has a live mapping for the whole session
    // or never gets one. Everything downstream branches on this instead of
    // re-asking, and nodePoints() is on the per-frame path.
    zeroCopy_ = cloud_->isMapped();

    // Resolved once, for the same reason: only an OocCloud carries an
    // attribute stream at all, and this object is torn down and rebuilt fresh
    // on every file switch (MainWindow::openCloud), so the cast can never
    // point at a stale file.
    attrCloud_ = dynamic_cast<OocCloud*>(cloud_);

    // mapper_ + actor_ sono UNICI per tutta la vita del LodManager: non se ne
    // crea uno nuovo ad ogni frame, si aggiorna solo il vtkPolyData che il
    // mapper riceve (vedi rebuildCloud). Questo è ciò che permette di
    // disegnare l'intera nuvola visibile con una sola draw call.
    mapper_ = vtkSmartPointer<vtkPolyDataMapper>::New();
    mapper_->SetScalarVisibility(true);
    mapper_->SetColorModeToDirectScalars();   // i colori RGB per punto vengono usati così come sono, senza mappatura tramite lookup table

    actor_ = vtkSmartPointer<CloudActor>::New();   // see CloudActor above
    actor_->SetMapper(mapper_);
    actor_->GetProperty()->SetRepresentationToPoints();  // disegna solo punti, non triangoli/wireframe
    actor_->GetProperty()->SetPointSize(2.0f);
    actor_->GetProperty()->LightingOff();   // points have no normals; skip lighting

    // Pre-load the top LOD levels synchronously so the first frame shows full
    // coarse coverage rather than a partial cloud.
    // Level 0: 1 node,   ~8 k pts,   ~128 KB
    // Level 1: ≤8 nodes, ~64 k pts,  ~1 MB
    // Level 2: ≤64,      ~512 k pts, ~8 MB   → instant with mmap page cache
    // Carica SUBITO (bloccante, sul thread corrente) i primi 3 livelli
    // dell'octree, che sono minuscoli rispetto alla nuvola intera: garantisce
    // che il primissimo frame mostri già una copertura completa (anche se
    // grossolana) invece di apparire vuoto finché i caricamenti asincroni
    // (enqueueLoad) non arrivano.
    preloadTopLevels(2);

    // Batch timer: coalesces all onNodeReady() calls that arrive within 16ms
    // (≈ one frame at 60fps) into a single rebuild + render.
    // Se arrivano 10 nodi caricati in asincrono nello stesso istante, senza
    // questo timer si farebbero 10 rebuild+render separati; col timer si fa
    // un solo rebuild dopo 16ms, quando probabilmente sono arrivati tutti.
    batchTimer_ = new QTimer(this);
    batchTimer_->setSingleShot(true);
    batchTimer_->setInterval(kBatchMinMs);
    connect(batchTimer_, &QTimer::timeout, this, &LodManager::onBatchTimeout);
}

LodManager::~LodManager()
{
    if (actorInScene_) renderer_->RemoveActor(actor_);
    if (boxesInScene_) renderer_->RemoveActor(boxActor_);
}

// ── Per-frame scene update ───────────────────────────────────────────────────

// updateScene() è il punto di ingresso chiamato ad ogni variazione della
// camera (drag, zoom, fine interazione) e una volta all'avvio: decide, per
// QUESTO frame, quali nodi dell'octree disegnare e CON QUANTI PUNTI CIASCUNO.
//
// I primi due passi lavorano solo sui METADATI dell'octree (bbox e conteggio
// punti di ogni nodo, già residenti in RAM): nessun punto viene letto e nessun
// array VTK viene allocato finché l'intero budget non è stato ripartito.
//   1. selectCut()   → taglio dell'octree guidato dalla necessità a schermo
//                      (i nodi lontani si fermano ai livelli alti da soli)
//   2. assignTakes() → quanto si eccede il budget e quanti punti spettano a
//                      ciascun nodo, pesando di più quelli vicini
//   3. ripiego sull'antenato per i nodi non ancora caricati
//   4. rebuildCloud() → unico passo che tocca i punti e costruisce la geometria
void LodManager::updateScene()
{
    // ── Throttle delle rivalutazioni durante il drag ─────────────────────────
    // Durante un trascinamento gli eventi di camera arrivano molto più in
    // fretta di quanto costi ricostruire la geometria: si rivaluta la LOD al
    // massimo ogni kInteractMinUpdateMs e per i frame intermedi si lascia in
    // scena quella corrente (che resta comunque corretta: i punti sono in
    // coordinate mondo, è la camera a muoversi).
    //
    // Il clipping range va invece aggiornato SEMPRE, anche per i frame la cui
    // rivalutazione viene saltata: è la camera a essersi mossa, e il frame
    // intermedio viene comunque disegnato. Saltarlo lasciava a quei frame il
    // near plane calcolato da VTK sui bounds dell'attore corrente, che zoomando
    // molto può tagliare proprio i punti inquadrati.
    if (cloud_->nodeCount() == 0) return;
    updateClippingRange();

    if (interacting_ && interactClock_.isValid()
        && interactClock_.elapsed() < kInteractMinUpdateMs)
        return;
    if (interacting_) interactClock_.restart();

    // ── Setup: camera, viewport, frustum ─────────────────────────────────────
    auto* cam  = renderer_->GetActiveCamera();
    int*  vwsz = renderer_->GetRenderWindow()->GetSize();

    // Viewport non ancora dimensionata (es. la primissima chiamata, fatta dal
    // costruttore di MainWindow prima che il widget sia mostrato/layoutato:
    // GetSize() torna 0x0). Con vp=0 ogni area proiettata si ritaglia a zero
    // (projectedScreenAreaPx), quindi ogni nodo apparirebbe senza necessità e
    // il taglio collasserebbe alla sola radice — pochissimi punti, schermo
    // praticamente nero finché qualcos'altro non forza un nuovo updateScene()
    // (es. muovendo il mouse). Meglio non produrre affatto quel frame: si
    // esce senza toccare firma/attore, e la vista si popola al resize reale
    // (vedi MainWindow::eventFilter, QEvent::Resize su vtkWidget_).
    if (vwsz[0] <= 0 || vwsz[1] <= 0) return;

    ViewInfo vi;
    vi.vpH = static_cast<float>(vwsz[1]);
    vi.vpW = static_cast<float>(vwsz[0]);
    const double aspect = (vi.vpH > 0.0f)
        ? static_cast<double>(vi.vpW) / static_cast<double>(vi.vpH) : 1.0;

    cam->GetPosition(vi.camPos);

    // I 6 piani del frustum di vista (in coordinate mondo): serviranno a
    // scartare subito i nodi dell'octree completamente fuori dall'inquadratura.
    cam->GetFrustumPlanes(aspect, vi.frustum);

    // focalPx converte l'angolo di campo (FOV) della camera in una "distanza
    // focale" espressa in pixel: serve più sotto (projectedDiamPx) per
    // stimare quanto grande apparirebbe UN nodo sullo schermo, in pixel,
    // conoscendo solo la sua distanza dalla camera e la sua dimensione reale.
    const double fovY_rad = vtkMath::RadiansFromDegrees(cam->GetViewAngle());
    vi.focalPx = vi.vpH / (2.0 * std::tan(fovY_rad * 0.5));

    // Matrice composita mondo→NDC, presa UNA SOLA VOLTA per frame: serve a
    // projectedScreenAreaPx per sapere DOVE cade a schermo il centro di un
    // nodo, e quindi quanta parte del suo ingombro finisce davvero dentro il
    // viewport. Un nodo vicino per metà fuori campo non deve reclamare budget
    // per la metà che nessuno vede.
    if (vtkMatrix4x4* m = cam->GetCompositeProjectionTransformMatrix(aspect, -1.0, 1.0)) {
        std::copy_n(&m->Element[0][0], 16, vi.proj);
        vi.projValid = true;
    }

    // A placed cloud (setModelMatrix): everything below works in the cloud's
    // own frame, so the camera goes there. scene = R·local + t, hence
    //   camera   local = Rᵀ(scene − t)
    //   plane    n·x + d = 0  →  (Rᵀn)·x_local + (n·t + d) = 0
    //   proj     world→NDC ∘ local→world
    if (hasModel_) {
        const double* c = vi.camPos;
        double d[3] = { c[0] - modelT_[0], c[1] - modelT_[1], c[2] - modelT_[2] };
        double lc[3];
        for (int i = 0; i < 3; ++i)
            lc[i] = modelR_[0][i] * d[0] + modelR_[1][i] * d[1] + modelR_[2][i] * d[2];
        std::copy_n(lc, 3, vi.camPos);
        for (int p = 0; p < 6; ++p) {
            double* pl = vi.frustum + 4 * p;
            double n[3];
            for (int i = 0; i < 3; ++i)
                n[i] = modelR_[0][i] * pl[0] + modelR_[1][i] * pl[1] + modelR_[2][i] * pl[2];
            pl[3] += pl[0] * modelT_[0] + pl[1] * modelT_[1] + pl[2] * modelT_[2];
            std::copy_n(n, 3, pl);
        }
        if (vi.projValid) {
            double out[16];
            for (int i = 0; i < 4; ++i)
                for (int j = 0; j < 4; ++j) {
                    double acc = 0.0;
                    for (int k = 0; k < 4; ++k) acc += vi.proj[4 * i + k] * model16_[4 * k + j];
                    out[4 * i + j] = acc;
                }
            std::copy_n(out, 16, vi.proj);
        }
    }

    // ── Parametri di qualità/budget, diversi se si sta trascinando la camera ─
    // spacing: spaziatura obiettivo dei punti a schermo, in pixel. È il
    // parametro che dà un significato ASSOLUTO alla domanda "quanti punti
    // servono per questo nodo": area proiettata / spacing². Durante il drag si
    // moltiplica per kInteractSpacingMul (2x → ~4x meno punti richiesti).
    // budget: tetto massimo di punti totali da disegnare in questo frame;
    // durante il drag è molto più basso (interactBudget_ vs stillBudget_).
    const float   spacing = targetSpacingPx_ * (interacting_ ? kInteractSpacingMul : 1.0f);
    const int64_t budget  = interacting_ ? interactBudget_ : stillBudget_;

    static const bool dbg = qEnvironmentVariableIsSet("OOC_LOD_DEBUG");

    // Diagnostica (solo con OOC_LOD_DEBUG): dove va il tempo di questa chiamata.
    QElapsedTimer phaseClock;
    qint64 nsCut = 0, nsFallback = 0;
    if (dbg) phaseClock.start();

    // ── 1. Taglio dell'octree: sola geometria, nessun budget ─────────────────
    // Si decide, in astratto (senza guardare cosa è già in RAM e senza ancora
    // guardare il budget), a QUALE LIVELLO fermarsi in ogni zona della vista:
    // si scende finché i figli coprono la necessità a schermo meglio del padre.
    // Tetto sui punti che il taglio può CONTENERE: quelli che verranno letti
    // interi da disco, non quelli che finiranno a schermo. Vedi kCutAvailMul.
    const int64_t availCap = std::max<int64_t>(
        static_cast<int64_t>(static_cast<double>(budget) * kCutAvailMul), kMinCutAvail);

    std::vector<CutNode> cut;
    LodManager::SelectStats selStats;
    selectCut(vi, spacing, availCap, cut, dbg ? &selStats : nullptr);

    // ── 2. Valutazione del budget: quanti punti per ciascun nodo ─────────────
    // Qui si misura di quanto la necessità totale eccede il budget e si
    // ripartisce quest'ultimo fra i nodi del taglio, dando più peso a quelli
    // vicini. Tutto su metadati: nessun punto letto, nessun array VTK creato.
    std::vector<NodeTake> takes;
    LodManager::BudgetStats budStats;
    assignTakes(cut, budget, takes, budStats);
    if (dbg) nsCut = phaseClock.nsecsElapsed();

    // ── 3. Renderable set con ripiego sull'antenato ──────────────────────────
    //
    //   For each wanted node:
    //   • If already cached → show it at target LOD.
    //   • If not cached     → enqueue its load AND show its nearest cached
    //                         ancestor as a coarse placeholder.
    //   This guarantees full cloud coverage from frame 1 (top levels are
    //   preloaded in the constructor) and progressively refines as loads arrive.
    //
    // Il taglio è la lista IDEALE, ma alcuni di quei nodi potrebbero non
    // essere ancora in cache (mai caricati prima, es. appena inquadrati per
    // la prima volta): per quei nodi si avvia un caricamento in background
    // (enqueueLoad) MA nel frattempo si mostra comunque qualcosa — il primo
    // antenato nell'albero (padre, nonno, ...) che risulta già in cache. Così
    // non si vedono mai buchi: nel peggiore dei casi si vede una versione più
    // grossolana (meno punti, area più ampia) finché il caricamento non finisce.
    //
    // Il take del nodo mancante viene TRASFERITO sull'antenato che lo
    // rimpiazza (e sommato a quello degli altri fratelli nella stessa
    // situazione): l'antenato copre il loro volume, quindi deve disegnare
    // altrettanti punti — al più quanti ne possiede davvero.
    // L'accumulo dei take per nodo usa takeScratch_ (un contatore per nodo,
    // indicizzato per nodo e tutto a zero fra un frame e l'altro) più l'elenco
    // dei nodi toccati: stesso risultato di una mappa hash, senza il suo costo
    // su ogni nodo del taglio ad ogni frame.
    takeTouched_.clear();
    auto addTake = [this](int idx, uint32_t t) {
        uint32_t& acc = takeScratch_[static_cast<size_t>(idx)];
        if (acc == 0) takeTouched_.push_back(idx);
        acc += t;
    };

    // I caricamenti asincroni in volo sono limitati (kMaxConcurrent, vedi
    // enqueueLoad): su una vista con centinaia/migliaia di nodi voluti ma non
    // ancora in cache (tipico al primo inquadramento di una zona reale), la
    // coda può facilmente eccedere quel tetto. Senza un ordine esplicito, il
    // giro di chi ottiene uno slot dipende dall'ordine di iterazione di
    // `takes` — arbitrario, non legato a cosa conta davvero. Si accodano
    // quindi i nodi PIÙ VICINI per primi: sono quelli il cui posto-antenato
    // è visivamente più evidente (coprono più schermo), quindi quelli per
    // cui l'attesa del caricamento si nota di più. Senza questo, una zona
    // vicina alla camera può restare rada per diversi secondi mentre lo
    // stesso numero di slot viene speso su nodi lontani e meno rilevanti.
    // (La distanza viaggia dentro NodeTake: il confronto dell'ordinamento è
    // una lettura di campo, non due ricerche in una mappa.)
    std::sort(takes.begin(), takes.end(),
              [](const NodeTake& a, const NodeTake& b) {
                  return a.dist < b.dist || (a.dist == b.dist && a.idx < b.idx);
              });

    // Diagnostica opzionale (export OOC_LOD_DEBUG=1): conta quante delle tile
    // volute NON sono ancora caricate e vengono quindi disegnate tramite
    // l'antenato grossolano — cioè quante appaiono più rade del dovuto. A
    // camera ferma questo numero deve scendere a 0: se resta > 0 la pipeline
    // di refinement è in stallo, e le tile restano rade finché non si muove
    // la scena (che rigenera l'evento di aggiornamento).
    int substituted = 0;

    for (const NodeTake& t : takes) {
        if (t.take == 0) continue;
        if (isReady(t.idx)) {
            // Già in cache: si può mostrare esattamente il nodo desiderato.
            addTake(t.idx, t.take);
        } else {
            ++substituted;
            // Walk up the tree to find the finest ancestor that actually has
            // points to draw.  Il test è nodeHasPoints(), non il solo stato
            // "ready": "ready" significa solo "risolto, nessun caricamento
            // pendente", e può valere anche per un nodo tornato vuoto. Un
            // antenato vuoto come ripiego non disegnerebbe niente, lasciando un
            // buco proprio dove serviva la copertura grossolana.
            int anc = cloud_->parentOf(t.idx);
            while (anc >= 0 && !nodeHasPoints(anc))
                anc = cloud_->parentOf(anc);
            if (anc >= 0) addTake(anc, t.take);

            // Avvia il caricamento asincrono del nodo desiderato, se non è
            // già in corso: quando arriverà (onNodeReady) sostituirà
            // l'antenato-placeholder con il dettaglio vero.
            //
            // MA non durante un drag: un nodo si carica intero (prefetch +
            // warmPages su tutte le sue pagine), e una rotazione inquadra nodi
            // nuovi ad ogni frame. Accodarli mentre si trascina riempie la coda
            // di I/O che compete con il thread della UI proprio quando serve
            // fluidità, e per giunta per un dettaglio che il frame successivo
            // avrà già superato. Si tengono gli antenati grossolani e si
            // raffina quando la camera si ferma (onCameraStill → updateScene
            // con interacting_ = false), che arriva dopo 120 ms di quiete.
            if (!interacting_
                && nodeState_[static_cast<size_t>(t.idx)] == kUnresolved)
                enqueueLoad(t.idx);
        }
    }

    // Avvia le letture anticipate dell'intera ondata appena accodata.
    startPrefetch();

    // Un nodo non può disegnare più punti di quanti ne possiede: la somma dei
    // take trasferiti sull'antenato può benissimo superare il suo pointCount.
    // Ordinati per indice: serve al confronto con la firma del frame precedente.
    std::sort(takeTouched_.begin(), takeTouched_.end());
    std::vector<NodeTake> renderable;
    renderable.reserve(takeTouched_.size());
    for (int idx : takeTouched_) {
        uint32_t& acc = takeScratch_[static_cast<size_t>(idx)];
        const uint32_t avail = cloud_->node(idx).pointCount;
        renderable.push_back(NodeTake{ idx, std::min(acc, avail) });
        acc = 0;                       // lascia lo scratch pulito per il prossimo frame
    }

    if (dbg) nsFallback = phaseClock.nsecsElapsed() - nsCut;

    if (dbg) {
        qInfo("[lod] cut=%zu substituted-by-ancestor=%d loading=%zu cached=%zu "
              "vp=%.0fx%.0f spacing=%.2fpx budget=%lld need=%lld granted=%lld "
              "overshoot=%.2f lambda=%.1f near/far-coverage=%.2f/%.2f "
              "interacting=%d | stop: leaf=%d coverage=%d nokids=%d availCap=%d nodeCap=%d "
              "| level=[%d..%d]",
              cut.size(), substituted, static_cast<size_t>(loadingCount_), cache_.size(),
              static_cast<double>(vi.vpW), static_cast<double>(vi.vpH),
              static_cast<double>(spacing),
              static_cast<long long>(budget),
              static_cast<long long>(budStats.desired),
              static_cast<long long>(budStats.granted),
              budStats.overshoot, budStats.lambda,
              budStats.nearFrac, budStats.farFrac,
              interacting_ ? 1 : 0,
              selStats.stopLeaf, selStats.stopCoverage, selStats.stopNoKids,
              selStats.stopAvailCap ? 1 : 0, selStats.stopNodeCap ? 1 : 0,
              selStats.minLevel, selStats.maxLevel);
    }

    // ── 4. Rebuild only when the rendered set OR its point counts changed ────
    // Ricostruire il vtkPolyData (rebuildCloud) ha un costo non banale: lo si
    // fa solo se qualcosa è EFFETTIVAMENTE cambiato rispetto al frame
    // precedente. I take variano in continuo con la distanza, quindi entrano
    // nella firma quantizzati (~12%): un movimento di camera che non sposta
    // percettibilmente la densità non paga alcun rebuild.
    const uint32_t quantSteps = interacting_ ? kTakeQuantStepsInteract
                                             : kTakeQuantStepsStill;
    std::vector<std::pair<int, uint32_t>> signature;
    signature.reserve(renderable.size());
    for (const NodeTake& t : renderable) {
        const uint32_t step = std::max<uint32_t>(1, t.take / quantSteps);
        signature.emplace_back(t.idx, t.take - (t.take % step));
    }
    if (signature == lastSignature_) return;
    lastSignature_ = std::move(signature);

    if (renderable.empty()) {
        // Nulla da mostrare (es. camera che guarda fuori dalla nuvola):
        // rimuove l'actor dalla scena invece di lasciarlo vuoto in giro.
        if (actorInScene_) {
            renderer_->RemoveActor(actor_);
            actorInScene_ = false;
        }
        visibleCount_  = 0;
        visiblePoints_ = 0;
        clearBoxes();
        return;
    }

    // Qui avviene la fusione vera e propria dei nodi scelti in un'unica
    // geometria VTK (vedi rebuildCloud più sotto): è l'ultimo passo prima
    // che i punti siano effettivamente pronti per essere disegnati.
    if (dbg) phaseClock.restart();
    const size_t drawn = rebuildCloud(renderable);
    if (dbg)
        qInfo("[lod] time: cut+budget %.2f ms, fallback+enqueue %.2f ms, rebuild %.2f ms (%zu pts)",
              nsCut / 1e6, nsFallback / 1e6, phaseClock.nsecsElapsed() / 1e6, drawn);

    if (!actorInScene_) {
        renderer_->AddActor(actor_);
        actorInScene_ = true;
    }
    // Statistiche mostrate nella status bar (non influenzano il rendering).
    // Si riporta ciò che è stato REALMENTE caricato in VTK, non la somma dei
    // pointCount dei nodi scelti: quest'ultima ignora sia i punti nascosti
    // dalla PointMask sia un'eventuale troncatura in rebuildCloud, e quindi
    // nasconderebbe proprio i casi in cui a schermo manca qualcosa.
    visibleCount_  = static_cast<int>(renderable.size());
    visiblePoints_ = static_cast<int>(drawn);

    // Overlay diagnostico della struttura dell'octree: si ricostruisce solo
    // qui, cioè solo quando l'insieme dei nodi disegnati è cambiato, così
    // durante un drag che non cambia la selezione non costa nulla.
    if (showBoxes_) rebuildBoxes(renderable, vi.frustum);
}

// ── Clipping range ───────────────────────────────────────────────────────────
void LodManager::updateClippingRange()
{
    auto* cam = renderer_->GetActiveCamera();

    // Reset clipping range from the FULL cloud AABB, not from the current
    // actor bounds (which only cover the active LOD subset).
    // Without this, VTK tightens the far plane on each Render() call based
    // on current actor bounds → GetFrustumPlanes() returns a shorter far
    // plane → far nodes fail the frustum test → actor bounds shrink further
    // → feedback loop that progressively hides nodes in distant areas.
    // Va fatto usando la bbox dell'INTERA nuvola (nota fin dal load()) e non
    // quella dell'actor corrente, altrimenti il volume di vista si restringe
    // progressivamente ad ogni frame (feedback loop) e la nuvola sparirebbe
    // a pezzi mano a mano che ci si allontana.
    double gb[6];
    cloudSceneBounds(gb);
    if (sceneBounds_[0] <= sceneBounds_[1])
        for (int c = 0; c < 3; ++c) {
            gb[2 * c]     = std::min(gb[2 * c],     sceneBounds_[2 * c]);
            gb[2 * c + 1] = std::max(gb[2 * c + 1], sceneBounds_[2 * c + 1]);
        }
    renderer_->ResetCameraClippingRange(gb);

    // Il near plane appena calcolato è una frazione FISSA dell'estensione
    // dell'INTERA nuvola (via la tolleranza del renderer), non della
    // distanza reale dalla geometria inquadrata: per questa nuvola resta
    // ~0.1% del far plane indipendentemente da quanto la camera si
    // avvicini. Zoomando molto su un dettaglio, la distanza vera scende
    // facilmente sotto quel valore — a quel punto il near plane taglia
    // (in GPU, e anche nel nostro stesso test inFrustum, che usa gli stessi
    // piani) proprio i punti che si vuole vedere: il modello sembra sparire
    // di colpo, tanto più repentino quanto più si era zoomati (più "in
    // dettaglio") quando si supera la soglia. Si stringe quindi il near in
    // base alla distanza camera→focal point (il centro dell'inquadratura,
    // cioè ciò che si sta davvero guardando), lasciando il far invariato: è
    // lui a dover restare legato alla bbox globale per evitare il feedback
    // loop descritto sopra, il near invece deve seguire lo zoom.
    const double focalDist  = cam->GetDistance();
    const double nearWanted = std::max(focalDist * 1e-3, 1e-6);
    double* range = cam->GetClippingRange();
    if (nearWanted < range[0])
        cam->SetClippingRange(nearWanted, range[1]);
}

void LodManager::cloudSceneBounds(double out[6]) const
{
    const float* b0 = cloud_->globalBmin();
    const float* b1 = cloud_->globalBmax();
    if (!hasModel_) {
        for (int c = 0; c < 3; ++c) { out[2 * c] = b0[c]; out[2 * c + 1] = b1[c]; }
        return;
    }
    for (int c = 0; c < 3; ++c) {
        out[2 * c]     =  std::numeric_limits<double>::max();
        out[2 * c + 1] = -std::numeric_limits<double>::max();
    }
    for (int k = 0; k < 8; ++k) {
        const double p[3] = { (k & 1) ? b1[0] : b0[0], (k & 2) ? b1[1] : b0[1], (k & 4) ? b1[2] : b0[2] };
        for (int i = 0; i < 3; ++i) {
            const double q = modelR_[i][0] * p[0] + modelR_[i][1] * p[1] + modelR_[i][2] * p[2] + modelT_[i];
            out[2 * i]     = std::min(out[2 * i],     q);
            out[2 * i + 1] = std::max(out[2 * i + 1], q);
        }
    }
}

void LodManager::setModelMatrix(const double* m)
{
    static const double kId[16] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
    if (!m) m = kId;
    std::copy_n(m, 16, model16_);
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) modelR_[i][j] = m[4 * i + j];
        modelT_[i] = m[4 * i + 3];
    }
    hasModel_ = !std::equal(m, m + 16, kId);
    auto apply = [&](vtkActor* a) {
        if (!a) return;
        if (!hasModel_) { a->SetUserMatrix(nullptr); return; }
        vtkNew<vtkMatrix4x4> mm;
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j) mm->SetElement(i, j, m[4 * i + j]);
        a->SetUserMatrix(mm);
    };
    apply(actor_);
    apply(boxActor_);
    lastSignature_.clear();   // the view of this cloud changed: re-evaluate
}

void LodManager::setSceneBounds(const double b[6])
{
    std::copy_n(b, 6, sceneBounds_);
}

// ── Coverage-driven octree cut ───────────────────────────────────────────────
//
//   Maintains a working set of nodes that ALWAYS tiles the entire visible
//   volume.  It starts as {root} and is refined greedily:
//
//     repeat:
//       pop the HUNGRIEST node (points needed / points stored)
//       if it is a leaf                                   → leave it (final)
//       gather its children that intersect the frustum
//       if the children's stored points match the need better than the node's
//          own do → do the swap (same space, more detail) and re-queue them
//       else → leave it (final): this level IS the best coverage for the need
//
//   "need" is an ABSOLUTE figure: how many points it takes to cover the node's
//   on-screen footprint at the target spacing (area_px / spacing²).  That is
//   what makes the stop criterion self-terminating per branch — a node 500 m
//   away needs a few hundred points, which some high level of the tree already
//   supplies, so that branch never walks down to the leaves; a node under the
//   camera needs tens of thousands and descends until it finds them.
//
//   The point budget plays NO part here.  The cut is pure geometry, and how
//   much of each node is actually drawn is decided afterwards by assignTakes().
//   Splitting the two is the whole point: a node can now be drawn PARTIALLY,
//   instead of the old node-granular budget test that had to take a node whole
//   or drop it whole (and therefore had to over-select by 1.5-2x to compensate).
//
//   Because every refinement replaces a node only with children that cover the
//   same space, the set never develops a hole — the whole model stays visible.
//
//   Ordering by hunger (the old projPx²/pointCount "starvation" metric, made
//   absolute) means that if the kMaxCutNodes guard rail ever trips, what got
//   refined is whatever looked emptiest, not an arbitrary prefix of the tree.
void LodManager::selectCut(const ViewInfo& vi, float spacingPx, int64_t availCap,
                           std::vector<CutNode>& cut, SelectStats* stats)
{
    cut.clear();
    if (stats) *stats = SelectStats{};
    // Se la radice stessa non è nel frustum, l'intera nuvola è fuori
    // dall'inquadratura: niente da mostrare, si esce subito.
    const NodeDesc& root = cloud_->node(0);
    if (!inFrustum(root.bmin, root.bmax, vi.frustum)) return;  // nothing visible

    // 1/spacing²: quanti punti servono per ogni pixel² di area proiettata.
    const float ptsPerPx2 = 1.0f / std::max(0.01f, spacingPx * spacingPx);

    // Coda a priorità (max-heap) ordinata per "fame":
    //     hunger = need / pointCount   ≈ quante volte il nodo è più spoglio di
    //                                    quanto la vista richieda
    // Si raffina sempre per primo il nodo che a video risulta più povero
    // rispetto a ciò che servirebbe.
    //
    // Il taglio in costruzione vive direttamente in `cut`: ogni nodo vi entra
    // una volta sola (keep) e la coda ne porta la POSIZIONE, così "togliere il
    // padre" è marcare il suo slot come morto (idx = -1) e non una
    // cancellazione da una mappa hash. Gli slot morti si compattano alla fine.
    struct Item { float hunger; int slot; };
    struct Less { bool operator()(const Item& a, const Item& b) const {
        return a.hunger < b.hunger;            // max-heap: hungriest on top
    }};
    std::priority_queue<Item, std::vector<Item>, Less> pq;

    cut.reserve(2048);
    int dead = 0;                              // slot marcati morti finora

    // usedAvail: punti che il taglio CONTIENE (non quelli che disegnerà). È la
    // grandezza che determina quanto si legge da disco e quanto lavoro fa il
    // rebuild, quindi è quella da tenere sotto controllo.
    int64_t usedAvail = 0;

    // Aggiunge un nodo al taglio. Tutto ciò che serve è nei METADATI (bbox +
    // pointCount): nessun punto viene letto qui.
    auto keep = [&](int idx) {
        const NodeDesc& n = cloud_->node(idx);
        float dist = 0.f;
        const float area = projectedScreenAreaPx(n, vi, dist);
        const float need = std::max(1.0f, area * ptsPerPx2);
        const float hunger = need / static_cast<float>(std::max(1u, n.pointCount));
        const int slot = static_cast<int>(cut.size());
        cut.push_back(CutNode{ idx, need, dist, n.pointCount });
        usedAvail += static_cast<int64_t>(n.pointCount);
        pq.push(Item{ hunger, slot });
    };

    keep(0);

    // Ciclo greedy: ad ogni iterazione si estrae il nodo più affamato e si
    // decide se "va bene così" (rimane nel taglio finale) oppure se conviene
    // sostituirlo con i suoi figli (più dettaglio, stessa area coperta).
    while (!pq.empty()) {
        const Item it = pq.top(); pq.pop();
        const int   nodeIdx  = cut[static_cast<size_t>(it.slot)].idx;
        const float nodeNeed = cut[static_cast<size_t>(it.slot)].need;
        const NodeDesc& nd = cloud_->node(nodeIdx);

        // Una foglia non ha figli: non si può scendere oltre, qualunque sia
        // la necessità.
        if (nd.childMask == 0) {
            if (stats) ++stats->stopLeaf;
            continue;
        }

        // Gather in-frustum children and their combined point count.
        // Si guarda SOLO agli otto figli, e tra questi si scartano subito
        // quelli completamente fuori dall'inquadratura (inFrustum): non ha
        // senso raffinare qualcosa che la camera non vede.
        int  kids[8]; int nk = 0;
        int64_t kidsPts = 0;
        int  nExisting = 0;
        for (int i = 0; i < 8; ++i) {
            if (nd.childIdx[i] < 0) continue;
            ++nExisting;
            const NodeDesc& cn = cloud_->node(nd.childIdx[i]);
            if (inFrustum(cn.bmin, cn.bmax, vi.frustum)) {
                kids[nk++] = nd.childIdx[i];
                kidsPts += static_cast<int64_t>(cn.pointCount);
            }
        }
        if (nk == 0) {                          // no visible children → keep parent
            if (stats) ++stats->stopNoKids;
            continue;
        }

        // ── Criterio di arresto: quale livello copre MEGLIO la necessità ─────
        // Su quest'area il padre offre nd.pointCount punti, i figli kidsPts
        // (tipicamente ~8x tanti). Si tiene il livello il cui conteggio è più
        // VICINO alla necessità; "vicino" va inteso in scala logaritmica,
        // perché i livelli distano un fattore ~8 l'uno dall'altro e quindi
        // contano i rapporti, non le differenze:
        //
        //     need/parent  >  kids/need     ⇔     need > sqrt(parent * kids)
        //
        // cioè si scende solo se la necessità supera la media geometrica fra
        // i due livelli. Un nodo lontano, che ha bisogno di poche centinaia di
        // punti, si ferma quindi ad un livello alto: non raggiunge mai le
        // foglie, che darebbero un dettaglio che nessuno vedrebbe.
        //
        // La scorciatoia "kidsPts <= nd.pointCount" vale SOLO se nk copre
        // tutti i figli esistenti: nd.pointCount rappresenta l'intero nodo,
        // mentre kidsPts qui somma solo i figli che sono passati il test
        // inFrustum. Un nodo a cavallo del bordo del frustum (tipicamente
        // uno vicino alla camera, che copre un angolo di vista ampio) ha
        // spesso solo 1-2 figli su 8 dentro l'inquadratura: kidsPts risulta
        // piccolo per un fatto puramente geometrico (il resto non si vede),
        // non perché quel livello sia già la copertura migliore. Applicare
        // comunque la scorciatoia in quel caso fermava il raffinamento della
        // PARTE VISIBILE troppo presto, con nodi vicini/laterali disegnati
        // troppo radi o del tutto assenti — bug osservato dopo il rework.
        if ((nk == nExisting && kidsPts <= static_cast<int64_t>(nd.pointCount)) ||
            static_cast<double>(nodeNeed) <=
                std::sqrt(static_cast<double>(nd.pointCount) *
                          static_cast<double>(kidsPts))) {
            if (stats) ++stats->stopCoverage;
            continue;                           // questo livello è già il migliore
        }

        // Tetto sui punti CONTENUTI dal taglio. Raffinare oltre questo punto
        // significherebbe caricare (interi) altri nodi che il budget non
        // potrebbe comunque mostrare: assignTakes li ridurrebbe a schegge, e
        // l'unico effetto netto sarebbe I/O in più su ogni frame. Ci si ferma
        // del tutto invece di saltare il singolo nodo: la coda è ordinata per
        // fame, quindi fermarsi qui lascia un taglio monotono (tutto ciò che
        // era più affamato di una certa soglia è stato raffinato, il resto no)
        // e le differenze di densità residue seguono la distanza, che l'occhio
        // legge come naturale.
        if (usedAvail - static_cast<int64_t>(nd.pointCount) + kidsPts > availCap) {
            if (stats) stats->stopAvailCap = true;
            break;
        }

        // Guard rail: il taglio non è più limitato dal budget (è pura
        // geometria), quindi ha bisogno di un tetto suo per il caso
        // patologico di una camera dentro un sottoalbero molto profondo.
        if (static_cast<int>(cut.size()) - dead + nk - 1 > kMaxCutNodes) {
            if (stats) stats->stopNodeCap = true;
            break;
        }

        // Commit the refinement.
        // Il nodo padre esce dal taglio, i suoi figli (che coprono la STESSA
        // area, solo con più dettaglio) entrano al suo posto e tornano in coda
        // per essere eventualmente raffinati ulteriormente al prossimo giro.
        cut[static_cast<size_t>(it.slot)].idx = -1;
        ++dead;
        usedAvail -= static_cast<int64_t>(nd.pointCount);
        for (int j = 0; j < nk; ++j) keep(kids[j]);
    }

    // Tolti gli slot morti, `cut` è il taglio definitivo per questo frame:
    // copre tutto il volume visibile (nessun buco, ogni area ha ALMENO il suo
    // nodo più grossolano) e porta con sé, per ogni nodo, quanti punti
    // servirebbero e a che distanza si trova — i due ingredienti di assignTakes().
    cut.erase(std::remove_if(cut.begin(), cut.end(),
                             [](const CutNode& c) { return c.idx < 0; }),
              cut.end());

    if (stats) {
        int minLv = INT_MAX, maxLv = -1;
        for (const CutNode& c : cut) {
            const int lv = cloud_->node(c.idx).level;
            minLv = std::min(minLv, lv);
            maxLv = std::max(maxLv, lv);
        }
        if (maxLv >= 0) { stats->minLevel = minLv; stats->maxLevel = maxLv; }
    }
}

// ── Budget evaluation: how many points each node actually draws ──────────────
//
//   Runs on the cut's metadata alone — no point payload, no VTK arrays. It
//   answers the two questions the old pipeline never asked explicitly:
//
//     1. by how much does this view exceed the budget?   (desired / budget)
//     2. given that, how many points does EACH node get?
//
//   Under budget, nothing is thinned: the budget is a ceiling, not a quota to
//   spend, so a modest view stays cheap and the quality slider keeps its effect
//   over its whole range.
//
//   Over budget, the shortfall is shared by WEIGHTED max-min fairness
//   ("water-filling"): every node is given λ·wᵢ points, clamped between a floor
//   (so nothing vanishes) and what it actually needs/owns, with λ chosen so the
//   total lands on the budget. The weight is the node's own need — which
//   already falls off as 1/d² — divided by a further (d/d_ref)^γ, so nearby
//   nodes get MORE than their proportional share and the overshoot is paid
//   mostly by the background.
//
//   The plain (unweighted) version of this is what rebuildCloud() used to do
//   after the fact: every node converged to the SAME take regardless of how
//   much screen it covered, so a tile 5 m away and one 500 m away were handed
//   the same number of points.
void LodManager::assignTakes(const std::vector<CutNode>& cut, int64_t budget,
                             std::vector<NodeTake>& takes, BudgetStats& bs)
{
    takes.clear();
    bs = BudgetStats{};
    if (cut.empty() || budget <= 0) return;
    takes.reserve(cut.size());

    // cap = quanti punti questo nodo può utilmente disegnare: né più di quanti
    // ne servono a schermo, né più di quanti ne possiede.
    auto capOf = [](const CutNode& c) -> int64_t {
        return std::min<int64_t>(static_cast<int64_t>(c.need), c.avail);
    };

    int64_t desired = 0;
    float   dMin = std::numeric_limits<float>::max();
    float   dMax = 0.f;
    size_t  iNear = 0, iFar = 0;       // diagnostica: nodo più vicino / più lontano
    for (size_t i = 0; i < cut.size(); ++i) {
        desired += capOf(cut[i]);
        if (cut[i].dist < dMin) { dMin = cut[i].dist; iNear = i; }
        if (cut[i].dist > dMax) { dMax = cut[i].dist; iFar  = i; }
    }
    bs.desired   = desired;
    bs.overshoot = static_cast<double>(desired) / static_cast<double>(budget);

    // ── Caso 1: ci si sta dentro ─────────────────────────────────────────────
    if (desired <= budget) {
        for (const CutNode& c : cut) {
            const int64_t t = capOf(c);
            if (t > 0) takes.push_back(NodeTake{ c.idx, static_cast<uint32_t>(t), c.dist });
        }
        bs.granted = desired;
        return;
    }

    // ── Caso 2: si eccede → ripartizione pesata sulla distanza ───────────────
    // dRef è la distanza di riferimento (il nodo più vicino). Ha un pavimento
    // legato all'estensione della vista: con la camera DENTRO un nodo, dMin
    // tende a 0 e senza pavimento quel singolo nodo si prenderebbe tutto il
    // budget lasciando il resto della vista al minimo sindacale.
    const float dRef = std::max({ dMin, dMax * 1e-3f, 1e-6f });

    std::vector<double> w(cut.size());
    std::vector<int64_t> cap(cut.size());
    std::vector<int64_t> flo(cut.size());
    int64_t floorSum = 0;
    for (size_t i = 0; i < cut.size(); ++i) {
        cap[i] = capOf(cut[i]);
        flo[i] = std::min<int64_t>(kMinTake, cap[i]);
        floorSum += flo[i];
        const double rel = std::clamp(static_cast<double>(cut[i].dist) / dRef, 1.0, 1e4);
        w[i] = static_cast<double>(cut[i].need) / std::pow(rel, static_cast<double>(kNearBias));
    }

    // Caso degenere: nemmeno i minimi ci stanno (budget minuscolo o taglio
    // enorme). Si scalano i minimi stessi, mantenendo almeno 1 punto per nodo
    // finché il budget lo consente: meglio tutto rado che metà vista assente.
    if (floorSum >= budget) {
        const double k = static_cast<double>(budget) / static_cast<double>(floorSum);
        int64_t granted = 0;
        for (size_t i = 0; i < cut.size(); ++i) {
            int64_t t = static_cast<int64_t>(static_cast<double>(flo[i]) * k);
            t = std::clamp<int64_t>(t, std::min<int64_t>(1, cap[i]), cap[i]);
            if (t > 0) {
                takes.push_back(NodeTake{ cut[i].idx, static_cast<uint32_t>(t), cut[i].dist });
                granted += t;
            }
        }
        bs.granted = granted;
        return;
    }

    // Σᵢ clamp(λ·wᵢ, floorᵢ, capᵢ) è monotona non decrescente in λ: si trova
    // per bisezione il λ che la porta sul budget. Poche decine di iterazioni su
    // qualche migliaio di nodi — aritmetica pura, nessun accesso ai dati.
    // Si conserva sempre l'estremo BASSO come risultato, così il totale resta
    // per costruzione ≤ budget: il tetto non viene mai sforato per arrotondamento.
    auto totalAt = [&](double lambda) {
        int64_t s = 0;
        for (size_t i = 0; i < cut.size(); ++i) {
            const int64_t t = static_cast<int64_t>(lambda * w[i]);
            s += std::clamp(t, flo[i], cap[i]);
        }
        return s;
    };

    double lo = 0.0, hi = 1.0;
    for (int it = 0; it < 64 && totalAt(hi) < budget; ++it) hi *= 2.0;
    for (int it = 0; it < 32; ++it) {
        const double mid = 0.5 * (lo + hi);
        if (totalAt(mid) > budget) hi = mid; else lo = mid;
    }
    const double lambda = lo;
    bs.lambda = lambda;

    int64_t granted = 0;
    for (size_t i = 0; i < cut.size(); ++i) {
        const int64_t t = std::clamp(static_cast<int64_t>(lambda * w[i]), flo[i], cap[i]);
        if (t > 0) {
            takes.push_back(NodeTake{ cut[i].idx, static_cast<uint32_t>(t), cut[i].dist });
            granted += t;
        }
        // Copertura = punti concessi / punti che servirebbero a schermo. È
        // questa (non take/disponibili) la grandezza che l'occhio legge come
        // densità, ed è quella su cui il peso della distanza deve vedersi.
        if (i == iNear && cut[i].need > 0) bs.nearFrac = t / static_cast<double>(cut[i].need);
        if (i == iFar  && cut[i].need > 0) bs.farFrac  = t / static_cast<double>(cut[i].need);
    }
    bs.granted = granted;
}

// ── Geometry helpers ─────────────────────────────────────────────────────────

// Stima quanto grande apparirebbe, IN PIXEL sullo schermo, il diametro della
// sfera che racchiude la bbox del nodo, vista dalla camera in (cx,cy,cz).
// È la base di projectedScreenAreaPx (area = ingombro²), da cui discende la
// "necessità" di punti del nodo: più il nodo è grande/vicino, più alto è
// projPx, più punti gli servono per essere disegnato alla densità obiettivo.
float LodManager::projectedDiamPx(const float* bmin, const float* bmax,
                                    double cx, double cy, double cz,
                                    double focalPx) const
{
    // r = raggio della sfera che contiene la bbox (metà della diagonale 3D).
    float dx = bmax[0]-bmin[0], dy = bmax[1]-bmin[1], dz = bmax[2]-bmin[2];
    float r  = std::sqrt(dx*dx + dy*dy + dz*dz) * 0.5f;

    // d = distanza dalla camera al PUNTO PIÙ VICINO della bbox, non al suo
    // centro. Per un nodo grande — la radice, che copre l'intera nuvola, è
    // il caso limite — la distanza dal centro sottostima grossolanamente
    // quanto appare vicino il nodo quando la camera si avvicina a un
    // bordo/angolo invece che al centro: zoomando su una feature ai margini
    // della nuvola il centro può restare a centinaia di metri anche con la
    // camera a pochi centimetri dalla geometria realmente inquadrata. La
    // "necessità" calcolata su quella distanza resta allora bassa, il
    // criterio di copertura in selectCut ferma il raffinamento già alla
    // radice, e a schermo restano solo i punti del livello più grossolano
    // dell'intera nuvola — il modello sembra sparire (tanto più evidente ad
    // alta risoluzione, perché sono gli stessi pochi punti spalmati su più
    // pixel). Il clamp per-asse alla bbox è la distanza punto-AABB standard;
    // con la camera dentro il nodo tutte e tre le coordinate si clampano su
    // se stesse e d = 0, che è il caso "riempie lo schermo" già gestito sotto.
    const float px = std::clamp(static_cast<float>(cx), bmin[0], bmax[0]);
    const float py = std::clamp(static_cast<float>(cy), bmin[1], bmax[1]);
    const float pz = std::clamp(static_cast<float>(cz), bmin[2], bmax[2]);
    float d = std::sqrt(static_cast<float>(
        (px-cx)*(px-cx) + (py-cy)*(py-cy) + (pz-cz)*(pz-cz)));

    if (d < 1e-6f) return 1e6f;   // camera dentro la bbox: trattalo come "enorme" a schermo (va sempre raffinato)
    // Proiezione prospettica standard: dimensione_a_schermo ≈ (dimensione_reale / distanza) × focale.
    // Il fattore ×2 converte il raggio r in un diametro.
    return (r / d) * static_cast<float>(focalPx) * 2.0f;
}

// Area in pixel² che il nodo occupa DENTRO il viewport.
//
// È la grandezza da cui discende tutto il resto: divisa per la spaziatura
// obiettivo al quadrato dà il numero di punti che servono davvero per
// disegnare quel nodo, e quindi sia il livello a cui fermare la discesa
// (selectCut) sia la quota di budget che gli spetta (assignTakes).
//
// Il ritaglio sul viewport non è un dettaglio: un nodo enorme e vicino, per
// tre quarti fuori campo, chiederebbe altrimenti quattro volte i punti che
// servono, rubandoli al resto della vista. Il disco proiettato viene
// approssimato col suo rettangolo a schermo e intersecato col viewport —
// stesso fattore di forma per tutti i nodi, quindi il confronto fra nodi
// resta corretto.
float LodManager::projectedScreenAreaPx(const NodeDesc& n, const ViewInfo& vi,
                                        float& distOut) const
{
    const float bcx = (n.bmin[0] + n.bmax[0]) * 0.5f;
    const float bcy = (n.bmin[1] + n.bmax[1]) * 0.5f;
    const float bcz = (n.bmin[2] + n.bmax[2]) * 0.5f;

    // Distanza punto-AABB (non centro-camera): stessa ragione di
    // projectedDiamPx qui sotto, e serve a sua volta ad assignTakes per il
    // peso "vicinanza" nel water-filling — un nodo enorme a cui la camera
    // si è avvicinata su un bordo deve pesare come vicino, non quanto il
    // suo centro, che per la radice può restare lontano centinaia di metri.
    const float ncx = std::clamp(static_cast<float>(vi.camPos[0]), n.bmin[0], n.bmax[0]);
    const float ncy = std::clamp(static_cast<float>(vi.camPos[1]), n.bmin[1], n.bmax[1]);
    const float ncz = std::clamp(static_cast<float>(vi.camPos[2]), n.bmin[2], n.bmax[2]);
    const double ddx = ncx - vi.camPos[0];
    const double ddy = ncy - vi.camPos[1];
    const double ddz = ncz - vi.camPos[2];
    distOut = static_cast<float>(std::sqrt(ddx*ddx + ddy*ddy + ddz*ddz));

    const float vpArea = vi.vpW * vi.vpH;

    const float diam = projectedDiamPx(n.bmin, n.bmax,
                                       vi.camPos[0], vi.camPos[1], vi.camPos[2],
                                       vi.focalPx);
    if (diam >= 1e6f) return vpArea;   // camera dentro il nodo: riempie lo schermo

    const float rPx = diam * 0.5f;
    if (!vi.projValid) return std::min(diam * diam, vpArea);

    // Centro del nodo proiettato in coordinate schermo (una sola mat-vec).
    const double* m = vi.proj;
    const double wclip = m[12]*bcx + m[13]*bcy + m[14]*bcz + m[15];
    if (wclip <= 1e-9) return std::min(diam * diam, vpArea);   // dietro/sulla camera
    const double xn = (m[0]*bcx + m[1]*bcy + m[2]*bcz + m[3]) / wclip;
    const double yn = (m[4]*bcx + m[5]*bcy + m[6]*bcz + m[7]) / wclip;
    const float  sx = static_cast<float>((xn * 0.5 + 0.5) * vi.vpW);
    const float  sy = static_cast<float>((yn * 0.5 + 0.5) * vi.vpH);

    // Rettangolo circoscritto al disco, intersecato col viewport.
    const float x0 = std::max(0.f,     sx - rPx);
    const float x1 = std::min(vi.vpW,  sx + rPx);
    const float y0 = std::max(0.f,     sy - rPx);
    const float y1 = std::min(vi.vpH,  sy + rPx);
    const float w  = std::max(0.f, x1 - x0);
    const float h  = std::max(0.f, y1 - y0);
    return std::min(w * h, vpArea);
}

// Test bbox-contro-frustum: true se il nodo (bmin,bmax) interseca il volume
// di vista della camera, false se ne è completamente fuori (va scartato).
bool LodManager::inFrustum(const float* bmin, const float* bmax,
                             const double planes[24])
{
    // Expand the bbox by 1 % of its longest edge before testing.
    // Eliminates precision-induced false culling of nodes near the frustum
    // boundary (right / top planes are the most susceptible).  The expansion
    // is relative so it scales correctly from synthetic demos to large UTM clouds.
    // "e" è un margine di tolleranza: senza, un nodo esattamente sul bordo del
    // frustum rischierebbe di essere scartato per un errore di arrotondamento
    // in virgola mobile (visibile come un lieve "popping" di nodi ai bordi
    // schermo durante il pan). Il margine è proporzionale alla dimensione del
    // nodo stesso, quindi funziona sia su una nuvola di demo di pochi metri
    // sia su una nuvola reale in coordinate UTM di centinaia di km.
    float dx = bmax[0]-bmin[0], dy = bmax[1]-bmin[1], dz = bmax[2]-bmin[2];
    float e = std::max({dx, dy, dz}) * 0.01f;

    // Classico test "punto più favorevole della bbox contro ciascuno dei 6
    // piani del frustum": per ogni piano si sceglie l'angolo della bbox più
    // vicino ad essere "dentro" (il segno di pl[0..2] dice da che lato sta il
    // piano) e si verifica che quell'angolo non sia comunque fuori. Se anche
    // il punto più favorevole è fuori da UN SOLO piano, il nodo è fuori vista.
    for (int p = 0; p < 6; ++p) {
        const double* pl = planes + p * 4;
        double px = pl[0] > 0 ? double(bmax[0])+e : double(bmin[0])-e;
        double py = pl[1] > 0 ? double(bmax[1])+e : double(bmin[1])-e;
        double pz = pl[2] > 0 ? double(bmax[2])+e : double(bmin[2])-e;
        if (pl[0]*px + pl[1]*py + pl[2]*pz + pl[3] < 0)
            return false;
    }
    return true;
}

// ── Which points of a node get drawn ─────────────────────────────────────────
//   Calls put(pointIndex, flag) for exactly `take` of the node's visible
//   points, in increasing index order, spread evenly over the node (a prefix
//   would follow the file's scan order, which is spatially correlated, and
//   show up as stripes).
//
//   Three cases, cheapest first. The point of telling them apart is that the
//   cost of the first two is proportional to the points DRAWN, not to the
//   points the node holds — and a node that has merely been labelled is the
//   second case, not the third. Only a node with points actually hidden needs
//   the full scan, because only there the set of drawable indices is not known
//   in advance.
namespace {

struct DrawSlice {
    int            idx;        // node
    const Point3f* pts;
    const uint8_t* flags;      // PointMask flags of the node, or nullptr
    uint32_t       count;      // points the node holds
    uint32_t       visible;    // … of which not hidden
    uint32_t       take;       // … of which drawn this frame (≤ visible)
    size_t         out;        // index of its first output point
    // Only when some source is switched off AND this node holds points of it:
    // the index ranges that belong to sources still on. `count` / `visible`
    // already refer to those ranges alone. nullptr = the whole node.
    const std::vector<std::pair<uint32_t, uint32_t>>* ranges = nullptr;
};

// (Not named "emit": that is a Qt macro, and it expands to nothing.)
template <class Put>
inline void forEachDrawn(const DrawSlice& s, Put&& put)
{
    const uint32_t take = s.take;
    if (take == 0) return;

    if (s.ranges) {
        // Some of the node belongs to a source that is off: same Bresenham walk
        // as the hidden-points case below, restricted to the ranges that stay.
        const uint32_t visible = s.visible;
        uint32_t rem = 0, emitted = 0;
        for (const auto& rg : *s.ranges) {
            for (uint32_t j = rg.first; j < rg.second && emitted < take; ++j) {
                const uint8_t flag = s.flags ? s.flags[j] : uint8_t{0};
                if (flag & kFlagHidden) continue;
                rem += take;
                if (rem >= visible) {
                    rem -= visible;
                    put(j, flag);
                    ++emitted;
                }
            }
            if (emitted >= take) break;
        }
        return;
    }

    if (s.visible == s.count) {
        // No hidden point: the k-th drawn point is ⌊k·count / take⌋. Stepped
        // incrementally (q, r = divmod(count, take); carry on the remainder),
        // which yields that same sequence without a division per point.
        const uint32_t q = s.count / take;
        const uint32_t r = s.count % take;
        uint32_t j = 0, err = 0;
        if (!s.flags) {
            for (uint32_t k = 0; k < take; ++k) {
                put(j, uint8_t{0});
                j += q; err += r;
                if (err >= take) { err -= take; ++j; }
            }
        } else {
            for (uint32_t k = 0; k < take; ++k) {
                put(j, s.flags[j]);
                j += q; err += r;
                if (err >= take) { err -= take; ++j; }
            }
        }
        return;
    }

    // Hidden points present: walk the node and keep `take` of its `visible`
    // points, Bresenham-style. The i-th visible point (i from 0) is kept iff
    // ⌊(i+1)·take / visible⌋ ≠ ⌊i·take / visible⌋, i.e. iff adding `take` to
    // the running remainder (i·take mod visible) reaches `visible`.
    const uint32_t visible = s.visible;
    uint32_t rem = 0, emitted = 0;
    for (uint32_t j = 0; j < s.count && emitted < take; ++j) {
        const uint8_t flag = s.flags[j];
        if (flag & kFlagHidden) continue;
        rem += take;
        if (rem >= visible) {
            rem -= visible;
            put(j, flag);
            ++emitted;
        }
    }
}

} // namespace

// ── Single-actor cloud rebuild ────────────────────────────────────────────────
//
//   Merges the given (node, take) pairs into a single vtkPolyData, drawing
//   `take` points of each node spread uniformly over the node's visible points.
//   Uses a poly-vertex cell (one cell, N point IDs) instead of N single-point
//   cells to minimize cell-array overhead.
//
//   Note this is where the budget is SPENT, not where it is decided: the take
//   of each node was fixed upstream by assignTakes() on metadata alone. All
//   that is left here is honouring it while the mask is applied — hidden points
//   are skipped and labeled points are rendered with the label colour instead
//   of the original RGB.
//
//   Two passes. The first sizes everything from metadata — how many points of
//   each node are drawable (PointMask keeps that count up to date, so no flag
//   is read here) and where in the output each node's run starts. The second
//   fills the VTK arrays; since every node's output range is known by then,
//   nodes are filled concurrently, each writing only its own range.
//
//   Returns the number of points actually uploaded — which is what the status
//   bar must report, since the mask (and, in the pathological case below, the
//   safety cap) can make it lower than what was granted.

// rebuildCloud() prende i nodi scelti da updateScene() (quelli già in cache),
// con quanti punti disegnarne per ciascuno, e li fonde in UN'UNICA geometria
// VTK (un vtkPolyData) da dare in pasto al mapper_ unico creato nel
// costruttore. È qui che la PointMask entra in gioco per l'ultima volta: i
// punti nascosti dall'utente vengono scartati proprio in questo passaggio,
// prima ancora di toccare la GPU.
size_t LodManager::rebuildCloud(const std::vector<NodeTake>& takes)
{
    // Safety cap on a single VTK upload. La ripartizione a monte (assignTakes)
    // sta già dentro al budget, ma i take vengono trasferiti sugli antenati per
    // i nodi non ancora caricati e sommati fra fratelli: questo tetto resta come
    // rete di sicurezza, ed è volutamente più alto del budget richiesto.
    const size_t kMaxRebuildPts =
        static_cast<size_t>(std::max<int64_t>(stillBudget_ * 2, 10'000'000));

    // ── Pass A: drawable points per node — metadata only ─────────────────────
    // Nessuna copia di geometria e nessuna lettura dei flag: quanti punti di
    // un nodo non sono nascosti lo sa già la PointMask (hiddenCount), che
    // tiene il conteggio aggiornato ad ogni modifica. Il take assegnato a
    // monte ragiona sul pointCount nominale e va ricondotto ai punti
    // effettivamente disegnabili.
    size_t total = 0;
    std::vector<DrawSlice> slices;
    slices.reserve(takes.size());
    // Kept ranges of the nodes cut by a source filter. Slices point into it,
    // so it must never reallocate while they are alive.
    std::vector<std::vector<std::pair<uint32_t, uint32_t>>> keptStore;
    keptStore.reserve(takes.size());

    for (const NodeTake& t : takes) {
        if (t.take == 0) continue;

        uint32_t nRaw = 0;
        const Point3f* pts = nodePoints(t.idx, nRaw);
        if (!pts) continue;   // non ancora caricato: skip (verrà mostrato l'antenato, gestito a monte in updateScene)

        const uint8_t* flags  = pointMask_ ? pointMask_->nodeFlags(t.idx) : nullptr;
        // The flag array has one entry per point of the node's DESCRIPTOR; a
        // payload that decoded to more points than that must not index past it.
        if (flags) nRaw = std::min(nRaw, cloud_->node(t.idx).pointCount);
        uint32_t hidden = flags ? std::min(pointMask_->hiddenCount(t.idx), nRaw) : 0u;
        uint32_t n      = nRaw - hidden;

        // ── Sources switched off ─────────────────────────────────────────────
        // Narrow the node to the runs of sources still on. A node made only of
        // sources that are off drops out here (n == 0), a mixed one gets its
        // kept ranges; a node whose points all stay is left untouched.
        const std::vector<std::pair<uint32_t, uint32_t>>* ranges = nullptr;
        if (srcFiltering_) {
            const auto runs = sourceRunsOf(t.idx, pts, nRaw);
            auto& kept = keptStore.emplace_back();
            uint32_t keptCount = 0;
            for (const SrcRun& r : *runs) {
                if (r.first >= nRaw) break;
                if (!SourceMask::test(srcVisible_, r.src)) continue;
                const uint32_t e = std::min(r.end, nRaw);
                if (!kept.empty() && kept.back().second == r.first) kept.back().second = e;
                else kept.emplace_back(r.first, e);
                keptCount += e - r.first;
            }
            if (keptCount == 0) { keptStore.pop_back(); continue; }
            if (keptCount == nRaw) {
                keptStore.pop_back();      // nothing of this node is off
            } else {
                ranges = &kept;
                hidden = 0;
                if (flags && pointMask_->hiddenCount(t.idx) > 0)
                    for (const auto& rg : kept)
                        for (uint32_t j = rg.first; j < rg.second; ++j)
                            hidden += (flags[j] & kFlagHidden) ? 1u : 0u;
                n = keptCount - hidden;
            }
        }
        if (n == 0) continue;

        const uint32_t take = std::min(t.take, n);
        slices.push_back(DrawSlice{ t.idx, pts, flags, nRaw, n, take, 0, ranges });
        total += take;
    }
    if (total == 0) return 0;   // tutto nascosto/vuoto: niente da disegnare

    // Rete di sicurezza: se mai la somma dei take superasse il tetto VTK, si
    // scala TUTTO proporzionalmente invece di troncare la lista, che
    // spegnerebbe intere zone della vista.
    size_t target = total;
    if (target > kMaxRebuildPts) {
        const double k = static_cast<double>(kMaxRebuildPts) / static_cast<double>(target);
        target = 0;
        for (DrawSlice& slice : slices) {
            slice.take = std::max<uint32_t>(1, static_cast<uint32_t>(slice.take * k));
            target += slice.take;
        }
    }
    if (target == 0) return 0;

    // Dove comincia, nell'output, il tratto di ciascun nodo: è ciò che permette
    // di riempire i nodi in parallelo senza che due thread scrivano mai nella
    // stessa zona.
    {
        size_t at = 0;
        for (DrawSlice& slice : slices) { slice.out = at; at += slice.take; }
    }

    const vtkIdType vn = static_cast<vtkIdType>(target);

    // ── Output buffers: reused across rebuilds, grown when needed ────────────
    // A regime un rebuild non alloca nulla: i buffer sono di LodManager (vedi
    // coordBuf_ in LodManager.h) e gli array VTK creati più sotto si limitano
    // a puntarci dentro.
    // I colori sono RGBA (alfa sempre 255): è il formato in cui VTK li carica
    // in GPU, e dandoglieli già così li usa direttamente; con tre componenti
    // ne costruiva lui una copia a quattro ad ogni rebuild.
    coordBuf_.ensure(target * 3);
    colBuf_.ensure(target * 4);
    float* const         coordBase = coordBuf_.data.get();
    unsigned char* const colBase   = colBuf_.data.get();

    // ── Pass B: fill arrays, honouring mask and colour mode ───────────────────
    // Qui si copiano davvero i punti (quelli non nascosti) nei due array,
    // decidendo il colore di ciascuno in base alla priorità:
    // etichetta (label) > overlay > modalità corrente.
    const bool densMode = (colorMode_ == ColorMode::Density && densityMap_);
    const bool elevMode = (colorMode_ == ColorMode::Elevation);
    const bool srcMode  = (colorMode_ == ColorMode::Source
                           && (paletteAlways_ || (attrCloud_ && attrCloud_->isMultiSource())));
    const auto& srcPal  = srcPalette_;

    // Attribute mode: split by whether the field gets a fixed categorical
    // palette (single pass, decided per point like density) or a continuous
    // ramp — which needs the actual min/max of what ends up on screen before
    // any colour can be chosen, so those points get a placeholder now and are
    // coloured in a second pass below once the range is known.
    // Falls back to false (plain RGB) when the loaded cloud isn't an OocCloud
    // or carries no attributes — attrCloud_ is null in that case.
    const bool attrMode       = (colorMode_ == ColorMode::Attribute && attrCloud_);
    const bool attrDiscrete   = attrMode && attrFieldIsDiscrete(attrField_);
    const bool attrContinuous = attrMode && !attrDiscrete;

    // Where the field sits in a record depends only on (file, field): resolved
    // once here instead of once per point.
    const AttrDecoder attrDecode  = attrMode ? makeAttrDecoder(*attrCloud_, attrField_)
                                             : AttrDecoder{};
    const AttrField   attrField   = attrField_;

    if (attrContinuous) {
        attrScratch_.assign(static_cast<size_t>(vn), 0.f);
        attrHasScratch_.assign(static_cast<size_t>(vn), uint8_t{0});
    }
    float* const   attrVal = attrContinuous ? attrScratch_.data()    : nullptr;
    uint8_t* const attrHas = attrContinuous ? attrHasScratch_.data() : nullptr;

    // Elevation uses the GLOBAL extent (not the current view's), so the ramp
    // is stable as the camera moves — a point at a given height is always the
    // same colour, in this frame or the next.
    const float elevMin   = cloud_->globalBmin()[2];
    const float elevRange = cloud_->globalBmax()[2] - elevMin;

    const PointMask*    mask    = pointMask_;
    const ColorOverlay* overlay = overlay_.get();
    const DensityMap*   dens    = densMode ? densityMap_ : nullptr;
    const OocCloud*     attrSrc = attrCloud_;

    // ── Chunks: runs of consecutive slices, ~kChunkPts points each ───────────
    // Un nodo è l'unità minima (il suo tratto di output è contiguo); nodi
    // piccoli vengono raggruppati perché un task per nodo costerebbe più del
    // lavoro che fa.
    static constexpr size_t kChunkPts       = 48'000;
    static constexpr size_t kParallelMinPts = 150'000;   // sotto: un solo thread
    std::vector<std::pair<size_t, size_t>> chunks;       // [first, last) in `slices`
    {
        const size_t chunkPts = (target >= kParallelMinPts) ? kChunkPts : target + 1;
        size_t first = 0, acc = 0;
        for (size_t i = 0; i < slices.size(); ++i) {
            acc += slices[i].take;
            if (acc >= chunkPts) {
                chunks.emplace_back(first, i + 1);
                first = i + 1;
                acc = 0;
            }
        }
        if (first < slices.size()) chunks.emplace_back(first, slices.size());
    }

    // Range of the continuous attribute actually on screen, per chunk (merged
    // after the join).
    struct MinMax { float lo, hi; };
    std::vector<MinMax> chunkRange(chunks.size(),
        MinMax{  std::numeric_limits<float>::infinity(),
                -std::numeric_limits<float>::infinity() });

    auto fillChunk = [&](int ci) {
        std::vector<uint8_t> attrFallback;   // one node's records when not mmap'd
        MinMax range = chunkRange[static_cast<size_t>(ci)];

        for (size_t si = chunks[static_cast<size_t>(ci)].first;
             si < chunks[static_cast<size_t>(ci)].second; ++si) {
            const DrawSlice& slice = slices[si];
            if (slice.take == 0) continue;

            const int      idx = slice.idx;
            const Point3f* pts = slice.pts;
            float*         cp  = coordBase + slice.out * 3;
            unsigned char* rp  = colBase   + slice.out * 4;
            size_t         o   = slice.out;   // output index (attrVal / attrHas)

            // Per-node density colour (used when per-point data not yet available).
            // Colore "di riserva" per l'intero nodo (usato finché la densità
            // per-singolo-punto non è stata ancora calcolata in background).
            std::array<uint8_t,3> nodeCol{};
            const std::vector<float>* ppd = nullptr;
            if (dens) {
                ppd     = dens->pointDensities(idx);
                nodeCol = dens->colorize(dens->densityForNode(idx));
                // Per-point densities are index-aligned with the node's points;
                // a block of any other length cannot be trusted per point.
                if (ppd && ppd->size() < slice.count) ppd = nullptr;
            }

            // Node's attribute records, index-aligned with `pts` (attribute i
            // belongs to point i — see OocCloud::loadNodeAttr). Zero-copy in the
            // common case (mmap); attrFallback is only touched when it isn't.
            //   Indexed through OocAttrRecords: a fixed stride for ordinary
            //   files, per-source runs for a multi-source one.
            OocAttrRecords attrRecs;
            if (attrMode) {
                const uint8_t* block = attrSrc->nodeAttrView(idx);
                if (!block && attrSrc->loadNodeAttr(idx, attrFallback)
                           && !attrFallback.empty())
                    block = attrFallback.data();
                if (block) attrRecs = attrSrc->attrRecords(idx, block);
            }

            // Overlay entries of this node. Points are visited in increasing
            // index order, so a forward cursor finds every hit.
            // The cursor advances by galloping (exponential probe + binary search),
            // not one entry at a time: in interact mode only a few hundred points
            // of a node are drawn, spread over [0, count), and a linear cursor
            // would still walk every overlay entry of the node each frame — after
            // a large AI-classify run that is millions of entries per rebuild, so
            // frame cost tracked the overlay size instead of the point budget.
            // Galloping costs O(1) per point when drawn points are dense and
            // O(log gap) when they are sparse.
            const ColorOverlay::NodeEntries* ovNode = nullptr;
            if (overlay) {
                auto it = overlay->byNode.find(idx);
                if (it != overlay->byNode.end() && !it->second.idx.empty())
                    ovNode = &it->second;
            }
            size_t ovPos = 0;
            auto overlayColour = [&](uint32_t j) -> const std::array<uint8_t, 3>* {
                const auto& ids = ovNode->idx;
                const size_t n  = ids.size();
                if (ovPos < n && ids[ovPos] < j) {
                    // Invariant: ids[lo] < j and (hi >= n or ids[hi] >= j).
                    size_t lo = ovPos, step = 1, hi = lo + 1;
                    while (hi < n && ids[hi] < j) { lo = hi; step <<= 1; hi = lo + step; }
                    ovPos = static_cast<size_t>(
                        std::lower_bound(ids.begin() + static_cast<ptrdiff_t>(lo + 1),
                                         ids.begin() + static_cast<ptrdiff_t>(std::min(hi, n)),
                                         j) - ids.begin());
                }
                if (ovPos < n && ids[ovPos] == j)
                    return &overlay->palette[ovNode->colour[ovPos]];
                return nullptr;
            };

            // ── Emissione ────────────────────────────────────────────────────
            // `base` colora un punto secondo la modalità corrente; qui sopra le
            // si antepongono etichetta e overlay, che hanno la precedenza. La
            // modalità è scelta UNA volta per nodo (lo switch qui sotto), non
            // una volta per punto: ogni ramo istanzia il proprio ciclo.
            auto run = [&](auto&& base) {
                // Cursori locali: restano nei registri per tutto il ciclo.
                float*         c  = cp;
                unsigned char* r  = rp;
                size_t         at = o;
                forEachDrawn(slice, [&](uint32_t j, uint8_t flag) {
                    const Point3f& p = pts[j];
                    c[0] = p.x; c[1] = p.y; c[2] = p.z;
                    c += 3;

                    if (flag & kFlagHasLabel) {
                        // Label colour overrides everything else.
                        // Un punto etichettato dall'utente (bottone "Label…") mostra
                        // sempre il colore dell'etichetta, a prescindere dalla modalità.
                        const LabelDef& ld = mask->label(flagLabelId(flag));
                        r[0] = ld.r; r[1] = ld.g; r[2] = ld.b;
                    } else if (const auto* oc = ovNode ? overlayColour(j) : nullptr) {
                        // Overlay (e.g. AI class) colour, below user labels.
                        r[0] = (*oc)[0]; r[1] = (*oc)[1]; r[2] = (*oc)[2];
                    } else {
                        base(j, p, r, at);
                    }
                    r[3] = 255;
                    r += 4;
                    ++at;
                });
                cp = c; rp = r; o = at;
            };

            if (dens) {
                // Colore per densità: usa il valore per-punto se già
                // calcolato (ppd), altrimenti il colore medio del nodo intero.
                if (ppd) {
                    const float* pd = ppd->data();
                    run([&](uint32_t j, const Point3f&, unsigned char* c, size_t) {
                        const std::array<uint8_t,3> col = dens->colorize(pd[j]);
                        c[0] = col[0]; c[1] = col[1]; c[2] = col[2];
                    });
                } else {
                    run([&](uint32_t, const Point3f&, unsigned char* c, size_t) {
                        c[0] = nodeCol[0]; c[1] = nodeCol[1]; c[2] = nodeCol[2];
                    });
                }
            } else if (attrDiscrete && attrRecs.valid()) {
                run([&](uint32_t j, const Point3f&, unsigned char* c, size_t) {
                    const int64_t v = static_cast<int64_t>(attrDecode(attrRecs[j]));
                    uint8_t ar, ag, ab;
                    discreteFieldColor(attrField, v, ar, ag, ab);
                    c[0] = ar; c[1] = ag; c[2] = ab;
                });
            } else if (attrContinuous && attrRecs.valid()) {
                // Coloured in the second pass below, once the on-screen range
                // is known; the placeholder keeps colArr fully initialised in
                // the meantime (this frame's actor is never shown half-written).
                run([&](uint32_t j, const Point3f&, unsigned char* c, size_t at) {
                    const float v = static_cast<float>(attrDecode(attrRecs[j]));
                    attrVal[at] = v;
                    attrHas[at] = 1;
                    range.lo = std::min(range.lo, v);
                    range.hi = std::max(range.hi, v);
                    c[0] = 0; c[1] = 0; c[2] = 0;
                });
            } else if (srcMode) {
                // One user-chosen colour per source file, straight from the
                // source id every point carries in pad.
                run([&](uint32_t, const Point3f& p, unsigned char* c, size_t) {
                    const auto& col = srcPal[p.pad];
                    c[0] = col[0]; c[1] = col[1]; c[2] = col[2];
                });
            } else if (elevMode) {
                // Recolour by height, independent of whatever is baked into
                // p.r/p.g/p.b — same blue→green→red ramp used at import for
                // files that arrived with no colour at all.
                run([&](uint32_t, const Point3f& p, unsigned char* c, size_t) {
                    const float t = (elevRange > 0) ? (p.z - elevMin) / elevRange : 0.5f;
                    uint8_t er, eg, eb;
                    CloudReader::colorFromElevation(t, er, eg, eb);
                    c[0] = er; c[1] = eg; c[2] = eb;
                });
            } else {
                // Caso normale: il colore RGB originale letto dal file sorgente
                // (o, per un file senza colore, la stessa rampa applicata una
                // volta sola all'import — vedi Elevation sopra per la versione
                // ricalcolata live).
                run([](uint32_t, const Point3f& p, unsigned char* c, size_t) {
                    c[0] = p.r; c[1] = p.g; c[2] = p.b;
                });
            }

            // Every slot of this node's run must hold a real point: the buffers
            // are reused and never cleared, so a slot left unwritten would show
            // whatever an earlier frame put there. That can only happen if the
            // mask's hidden count and its flags ever disagreed; repeating a
            // point is invisible, a stale one is not.
            for (const size_t end = slice.out + slice.take; o < end; ++o) {
                const bool have = o > slice.out;
                const float*         sc = have ? cp - 3 : &pts[0].x;
                const unsigned char  sr[3] = { have ? rp[-4] : pts[0].r,
                                               have ? rp[-3] : pts[0].g,
                                               have ? rp[-2] : pts[0].b };
                cp[0] = sc[0]; cp[1] = sc[1]; cp[2] = sc[2];
                rp[0] = sr[0]; rp[1] = sr[1]; rp[2] = sr[2]; rp[3] = 255;
                cp += 3; rp += 4;
            }
        }
        chunkRange[static_cast<size_t>(ci)] = range;
    };

    parallelFor(&fillPool_, static_cast<int>(chunks.size()), fillChunk);

    // ── Pass B2: colour the deferred continuous-attribute points ─────────────
    //   Runs only when attrContinuous actually produced deferred points; a
    //   render with zero visible points, or one where every point was label-
    //   overridden, leaves lo > hi and this pass does nothing.
    if (attrContinuous) {
        float attrRunMin =  std::numeric_limits<float>::infinity();
        float attrRunMax = -std::numeric_limits<float>::infinity();
        for (const MinMax& r : chunkRange) {
            attrRunMin = std::min(attrRunMin, r.lo);
            attrRunMax = std::max(attrRunMax, r.hi);
        }
        if (attrRunMin <= attrRunMax) {
            const float lo    = attrRunMin;
            const float range = (attrRunMax > lo) ? (attrRunMax - lo) : 1.f;
            static constexpr size_t kBlock = 65'536;
            const size_t nTot   = static_cast<size_t>(vn);
            const int    blocks = static_cast<int>((nTot + kBlock - 1) / kBlock);
            parallelFor(&fillPool_, blocks, [&](int b) {
                const size_t k0 = static_cast<size_t>(b) * kBlock;
                const size_t k1 = std::min(nTot, k0 + kBlock);
                for (size_t k = k0; k < k1; ++k) {
                    if (!attrHas[k]) continue;   // label-coloured; leave as is
                    const float t = (attrVal[k] - lo) / range;
                    uint8_t ar, ag, ab;
                    CloudReader::colorFromElevation(std::clamp(t, 0.f, 1.f), ar, ag, ab);
                    colBase[k*4 + 0] = ar; colBase[k*4 + 1] = ag; colBase[k*4 + 2] = ab;
                }
            });
        }
    }

    // ── VTK arrays: thin wrappers over the buffers above (no copy) ────────────
    // save = 1: VTK non possiede né libera questa memoria. Gli oggetti array
    // sono nuovi ad ogni rebuild (costano nulla), così il mapper vede dati
    // nuovi senza dover ragionare sui tempi di modifica.
    auto coordArr = vtkSmartPointer<vtkFloatArray>::New();
    coordArr->SetNumberOfComponents(3);
    coordArr->SetArray(coordBase, vn * 3, 1);

    auto colArr = vtkSmartPointer<vtkUnsignedCharArray>::New();
    colArr->SetNumberOfComponents(4);
    colArr->SetName("Colors");
    colArr->SetArray(colBase, vn * 4, 1);

    auto vpts = vtkSmartPointer<vtkPoints>::New();
    vpts->SetData(coordArr);

    // ── Single poly-vertex cell: offsets=[0,N], connectivity=[0..N-1] ─────────
    // Invece di creare N "celle punto" separate (N piccoli oggetti, overhead
    // enorme su milioni di punti), si crea UNA sola cella "poly-vertex" che
    // dice a VTK "disegna i punti con indice 0,1,2,...,N-1 come singoli
    // vertici": stesso risultato visivo, frazione del costo.
    // La connettività è sempre la sequenza identità: resta valida per qualunque
    // N non superiore a quanto già scritto, quindi si riscrive solo quando il
    // buffer cresce (e a 32 bit: il budget massimo sta ben sotto 2^31).
    if (connBuf_.ensure(target)) connFilled_ = 0;
    if (connFilled_ < target) {
        int32_t* cptr = connBuf_.data.get();
        std::iota(cptr + connFilled_, cptr + connBuf_.capacity,
                  static_cast<int32_t>(connFilled_));
        connFilled_ = connBuf_.capacity;
    }
    auto conn = vtkSmartPointer<vtkTypeInt32Array>::New();
    conn->SetArray(connBuf_.data.get(), vn, 1);

    auto offsets = vtkSmartPointer<vtkTypeInt32Array>::New();
    offsets->SetNumberOfTuples(2);
    offsets->SetValue(0, 0);
    offsets->SetValue(1, static_cast<vtkTypeInt32>(vn));

    auto verts = vtkSmartPointer<vtkCellArray>::New();
    verts->SetData(offsets, conn);

    // Geometria finale: punti + la cella poly-vertex + i colori per punto.
    auto poly = vtkSmartPointer<vtkPolyData>::New();
    poly->SetPoints(vpts);
    poly->SetVerts(verts);
    poly->GetPointData()->SetScalars(colArr);

    // ── Bounds and ranges VTK would otherwise scan the points for ────────────
    // (see CloudActor / seedComponentRanges above). Union of the drawn nodes'
    // boxes; done last, after nothing modifies the arrays any more.
    {
        double b[6] = {  std::numeric_limits<double>::max(), -std::numeric_limits<double>::max(),
                         std::numeric_limits<double>::max(), -std::numeric_limits<double>::max(),
                         std::numeric_limits<double>::max(), -std::numeric_limits<double>::max() };
        for (const DrawSlice& slice : slices) {
            if (slice.take == 0) continue;
            const NodeDesc& nd = cloud_->node(slice.idx);
            for (int c = 0; c < 3; ++c) {
                b[2*c]     = std::min(b[2*c],     static_cast<double>(nd.bmin[c]));
                b[2*c + 1] = std::max(b[2*c + 1], static_cast<double>(nd.bmax[c]));
            }
        }
        if (b[0] <= b[1]) {
            static_cast<CloudActor*>(actor_.Get())->SetKnownBounds(b);
            seedComponentRanges(coordArr, b);
            const double colRange[8] = { 0, 255, 0, 255, 0, 255, 255, 255 };
            seedComponentRanges(colArr, colRange);
        }
    }

    // Sostituisce l'input del mapper_ (sempre lo stesso oggetto, creato nel
    // costruttore): al prossimo Render() la GPU disegnerà questa nuova
    // geometria al posto della precedente.
    mapper_->SetInputData(poly);
    return target;
}

// ═════════════════════════════════════════════════════════════════════════════
// Octree bounding-box overlay (diagnostica della struttura di partizionamento)
// ═════════════════════════════════════════════════════════════════════════════
//
//   Disegna il wireframe delle AABB dei nodi dell'octree che coprono la vista
//   corrente. Il colore di ogni scatola dice quanto dei punti DISPONIBILI in
//   quella porzione di spazio si sta effettivamente vedendo:
//
//       rapporto = punti disegnati dentro il nodo / punti totali del sottoalbero
//
//   rosso (0 %) → arancione → giallo → verde (100 %, dettaglio pieno).
//
//   L'insieme delle scatole è: i nodi del "taglio" LOD corrente (quelli che
//   LodManager sta davvero disegnando) più kBoxLevelsBelowCut livelli sotto di
//   essi — questi ultimi sono i nodi che esistono su disco ma di cui non si
//   mostra alcun punto, quindi appaiono rossi: è lì che c'è dettaglio non
//   caricato. Non si risale invece sopra il taglio, altrimenti poche scatole
//   enormi (radice compresa) coprirebbero tutte le altre.

static constexpr int kBoxLevelsBelowCut = 1;
static constexpr int kMaxBoxes          = 50'000;   // tetto di sicurezza

// Rampa rosso → arancione → giallo → verde.
// Il rapporto viene passato per una radice quadrata prima di indicizzare la
// rampa: la distribuzione reale è fortemente sbilanciata verso lo zero (un
// nodo interno tiene internalMax punti su milioni nel suo sottoalbero), e
// senza questa compressione quasi tutto sarebbe indistinguibilmente rosso.
void LodManager::ratioColor(float ratio, unsigned char rgb[3])
{
    float t = std::sqrt(std::clamp(ratio, 0.0f, 1.0f));

    // Stop della rampa a t = 0, 1/3, 2/3, 1.
    static const float kStops[4][3] = {
        { 255.f,  40.f,  40.f },   // rosso   — nulla / quasi nulla visualizzato
        { 255.f, 150.f,  20.f },   // arancio
        { 245.f, 235.f,  30.f },   // giallo
        {  50.f, 210.f,  70.f },   // verde   — dettaglio pieno
    };

    float  x = t * 3.0f;
    int    i = std::min(2, static_cast<int>(x));
    float  f = x - static_cast<float>(i);
    for (int c = 0; c < 3; ++c)
        rgb[c] = static_cast<unsigned char>(
            std::lround(kStops[i][c] + (kStops[i+1][c] - kStops[i][c]) * f));
}

// Punti totali contenuti nell'intero sottoalbero di ogni nodo (nodo incluso).
// È il DENOMINATORE del rapporto: "quanti punti esisterebbero qui se si
// scendesse fino alle foglie". Si calcola una sola volta, ordinando i nodi per
// livello decrescente e sommando ciascuno nel proprio padre: quando si
// processa un nodo, tutti i suoi figli (livello maggiore) sono già stati sommati.
void LodManager::ensureSubtreeTotals()
{
    const int n = cloud_->nodeCount();
    if (static_cast<int>(subtreeTotal_.size()) == n) return;

    subtreeTotal_.resize(n);
    for (int i = 0; i < n; ++i)
        subtreeTotal_[i] = static_cast<int64_t>(cloud_->node(i).pointCount);

    std::vector<int> order(n);
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [this](int a, int b) {
        return cloud_->node(a).level > cloud_->node(b).level;
    });
    for (int idx : order) {
        int p = cloud_->parentOf(idx);
        if (p >= 0) subtreeTotal_[p] += subtreeTotal_[idx];
    }
}

void LodManager::setShowNodeBoxes(bool on)
{
    if (showBoxes_ == on) return;
    showBoxes_ = on;
    if (!on) { clearBoxes(); return; }
    // Forza il prossimo updateScene() a rifare il lavoro: l'overlay viene
    // costruito solo quando l'insieme dei nodi disegnati cambia.
    lastSignature_.clear();
}

void LodManager::clearBoxes()
{
    if (boxesInScene_) {
        renderer_->RemoveActor(boxActor_);
        boxesInScene_ = false;
    }
    boxStats_ = BoxStats{};
}

void LodManager::rebuildBoxes(const std::vector<NodeTake>& rendered,
                              const double frustumPlanes[24])
{
    ensureSubtreeTotals();
    const int n = cloud_->nodeCount();

    // ── 1. Punti realmente a schermo dentro il volume di ogni nodo ────────────
    // Ogni nodo disegnato contribuisce i propri punti a sé stesso e a TUTTI i
    // suoi antenati (i punti stanno fisicamente dentro le loro bbox). Ogni
    // punto appartiene a un solo nodo, quindi non ci sono doppi conteggi.
    // Si conta il TAKE, non il pointCount del nodo: da quando il budget viene
    // ripartito per nodo, un nodo del taglio disegna quasi sempre solo una
    // parte dei punti che possiede, e usare il conteggio nominale farebbe
    // mentire sia le scatole sia la percentuale in status bar.
    shownScratch_.assign(n, 0);
    std::unordered_set<int> renderedSet;
    renderedSet.reserve(rendered.size() * 2);
    for (const NodeTake& t : rendered) {
        renderedSet.insert(t.idx);
        const int64_t pc = static_cast<int64_t>(t.take);
        for (int a = t.idx; a >= 0; a = cloud_->parentOf(a))
            shownScratch_[a] += pc;
    }

    // ── 2. Discesa dell'albero per raccogliere le scatole da disegnare ────────
    // depthBelow: −1 finché si è SOPRA il taglio LOD (nessun antenato
    // disegnato); 0 sul nodo del taglio; ≥1 nei nodi sotto al taglio, che sono
    // quelli con rapporto 0 (dettaglio esistente ma non mostrato).
    struct Item { int idx; int depthBelow; };
    std::vector<Item> stack;
    stack.push_back({ 0, -1 });

    std::vector<int> boxes;
    boxes.reserve(rendered.size() * 4);

    int64_t availTotal = 0;
    int     minLv = INT_MAX, maxLv = -1;
    int     emptyBoxes = 0, filledBoxes = 0;

    while (!stack.empty()) {
        const Item it = stack.back(); stack.pop_back();
        const NodeDesc& nd = cloud_->node(it.idx);

        // Fuori dall'inquadratura: né la scatola né il suo sottoalbero
        // interessano (stesso criterio usato dalla selezione LOD).
        if (!inFrustum(nd.bmin, nd.bmax, frustumPlanes)) continue;

        const bool isCut = (renderedSet.count(it.idx) != 0);

        if (isCut) {
            minLv = std::min(minLv, nd.level);
            maxLv = std::max(maxLv, nd.level);
            // Nodo del taglio SENZA antenati disegnati: la sua area non è
            // coperta da nessun'altra scatola, quindi il suo sottoalbero conta
            // una volta sola nel totale dei punti "disponibili" in vista.
            if (it.depthBelow < 0) availTotal += subtreeTotal_[it.idx];
        }

        if ((isCut || it.depthBelow >= 1) && static_cast<int>(boxes.size()) < kMaxBoxes) {
            boxes.push_back(it.idx);
            if (shownScratch_[it.idx] > 0) ++filledBoxes; else ++emptyBoxes;
        }

        const int childDepth = isCut ? 1
                             : (it.depthBelow >= 1 ? it.depthBelow + 1 : -1);

        for (int i = 0; i < 8; ++i) {
            const int c = nd.childIdx[i];
            if (c < 0) continue;
            // Si scende se c'è ancora qualcosa di disegnato più in basso
            // (shownScratch_ > 0 → il taglio passa di lì) oppure finché non si
            // superano i livelli di "dettaglio mancante" che si vogliono mostrare.
            if (shownScratch_[c] > 0 || childDepth < 0 || childDepth <= kBoxLevelsBelowCut)
                stack.push_back({ c, childDepth });
        }
    }

    // ── 3. Statistiche per la status bar ──────────────────────────────────────
    boxStats_ = BoxStats{};
    boxStats_.boxes       = static_cast<int>(boxes.size());
    boxStats_.drawnNodes  = filledBoxes;
    boxStats_.emptyNodes  = emptyBoxes;
    boxStats_.shownPoints = shownScratch_.empty() ? 0 : shownScratch_[0];
    boxStats_.availPoints = availTotal;
    boxStats_.ratio       = availTotal > 0
        ? static_cast<float>(static_cast<double>(boxStats_.shownPoints) /
                             static_cast<double>(availTotal))
        : 0.0f;
    boxStats_.minLevel    = (maxLv >= 0) ? minLv : 0;
    boxStats_.maxLevel    = (maxLv >= 0) ? maxLv : 0;

    if (boxes.empty()) { clearBoxes(); return; }

    // ── 4. Geometria: 8 vertici + 12 spigoli per scatola ──────────────────────
    const vtkIdType nb = static_cast<vtkIdType>(boxes.size());
    const vtkIdType nv = nb * 8;
    const vtkIdType ne = nb * 12;

    auto coordArr = vtkSmartPointer<vtkFloatArray>::New();
    coordArr->SetNumberOfComponents(3);
    coordArr->SetNumberOfTuples(nv);
    float* cp = coordArr->GetPointer(0);

    auto colArr = vtkSmartPointer<vtkUnsignedCharArray>::New();
    colArr->SetNumberOfComponents(3);
    colArr->SetName("BoxColors");
    colArr->SetNumberOfTuples(nv);
    unsigned char* rp = colArr->GetPointer(0);

    auto conn = vtkSmartPointer<vtkIdTypeArray>::New();
    conn->SetNumberOfTuples(ne * 2);
    vtkIdType* cn = conn->GetPointer(0);

    auto offsets = vtkSmartPointer<vtkIdTypeArray>::New();
    offsets->SetNumberOfTuples(ne + 1);
    vtkIdType* of = offsets->GetPointer(0);
    for (vtkIdType e = 0; e <= ne; ++e) of[e] = e * 2;

    // Coppie di vertici che formano i 12 spigoli di un cubo, con la numerazione
    // dei vertici usata sotto (bit 0 = x, bit 1 = y, bit 2 = z).
    static const int kEdges[12][2] = {
        {0,1},{2,3},{4,5},{6,7},   // lungo x
        {0,2},{1,3},{4,6},{5,7},   // lungo y
        {0,4},{1,5},{2,6},{3,7},   // lungo z
    };

    for (vtkIdType b = 0; b < nb; ++b) {
        const int idx = boxes[b];
        const NodeDesc& nd = cloud_->node(idx);

        const float ratio = subtreeTotal_[idx] > 0
            ? static_cast<float>(static_cast<double>(shownScratch_[idx]) /
                                 static_cast<double>(subtreeTotal_[idx]))
            : 0.0f;
        unsigned char col[3];
        ratioColor(ratio, col);

        // Le bbox di nodi adiacenti condividono le facce: senza un piccolo
        // rientro gli spigoli coincidenti farebbero z-fighting e la griglia
        // apparirebbe tratteggiata. L'1 % è relativo alla dimensione del nodo,
        // quindi funziona a ogni livello dell'octree.
        float lo[3], hi[3];
        for (int c = 0; c < 3; ++c) {
            const float pad = (nd.bmax[c] - nd.bmin[c]) * 0.01f;
            lo[c] = nd.bmin[c] + pad;
            hi[c] = nd.bmax[c] - pad;
        }

        const vtkIdType base = b * 8;
        for (int v = 0; v < 8; ++v) {
            *cp++ = (v & 1) ? hi[0] : lo[0];
            *cp++ = (v & 2) ? hi[1] : lo[1];
            *cp++ = (v & 4) ? hi[2] : lo[2];
            *rp++ = col[0]; *rp++ = col[1]; *rp++ = col[2];
        }
        for (int e = 0; e < 12; ++e) {
            *cn++ = base + kEdges[e][0];
            *cn++ = base + kEdges[e][1];
        }
    }

    auto vpts = vtkSmartPointer<vtkPoints>::New();
    vpts->SetData(coordArr);

    auto lines = vtkSmartPointer<vtkCellArray>::New();
    lines->SetData(offsets, conn);

    auto poly = vtkSmartPointer<vtkPolyData>::New();
    poly->SetPoints(vpts);
    poly->SetLines(lines);
    poly->GetPointData()->SetScalars(colArr);

    if (!boxMapper_) {
        boxMapper_ = vtkSmartPointer<vtkPolyDataMapper>::New();
        boxMapper_->SetScalarVisibility(true);
        boxMapper_->SetColorModeToDirectScalars();

        boxActor_ = vtkSmartPointer<vtkActor>::New();
        boxActor_->SetMapper(boxMapper_);
        boxActor_->GetProperty()->SetRepresentationToWireframe();
        boxActor_->GetProperty()->SetLineWidth(1.0f);
        boxActor_->GetProperty()->LightingOff();
        boxActor_->PickableOff();   // non deve interferire con lasso/picking
        if (vtkMatrix4x4* um = actor_->GetUserMatrix()) boxActor_->SetUserMatrix(um);
    }
    boxMapper_->SetInputData(poly);

    if (!boxesInScene_) {
        renderer_->AddActor(boxActor_);
        boxesInScene_ = true;
    }
}

// ── PointMask support ─────────────────────────────────────────────────────────

void LodManager::setPointMask(PointMask* mask)
{
    pointMask_ = mask;
    lastSignature_.clear();   // force rebuild on next updateScene()
}

void LodManager::maskChanged()
{
    lastSignature_.clear();   // force rebuild on next updateScene()
}

void LodManager::setSourceVisibility(const SourceMask::Bits& visible)
{
    srcVisible_ = visible;
    bool all = true;
    for (uint64_t w : visible) all &= (w == ~0ull);
    srcFiltering_ = !all && attrCloud_ && attrCloud_->isMultiSource();
    lastSignature_.clear();   // force rebuild on next updateScene()
}

void LodManager::setSourcePalette(const std::array<std::array<uint8_t, 3>, 256>& palette)
{
    srcPalette_ = palette;
    lastSignature_.clear();
}

std::shared_ptr<const LodManager::SrcRuns>
LodManager::sourceRunsOf(int nodeIdx, const Point3f* pts, uint32_t n)
{
    auto& slot = srcRuns_[static_cast<size_t>(nodeIdx)];
    if (slot && (slot->empty() ? n == 0 : slot->back().end == n)) return slot;
    auto runs = std::make_shared<SrcRuns>();
    for (uint32_t j = 0; j < n;) {
        uint32_t k = j + 1;
        while (k < n && pts[k].pad == pts[j].pad) ++k;
        runs->push_back({ j, k, pts[j].pad });
        j = k;
    }
    slot = std::move(runs);
    return slot;
}

void LodManager::setColorOverlay(std::shared_ptr<const ColorOverlay> overlay)
{
    overlay_ = std::move(overlay);
    lastSignature_.clear();   // force rebuild on next updateScene()
}

// ── Top-level synchronous preload ────────────────────────────────────────────
//
//   Loads octree levels 0..maxLevel on the calling thread.
//   With mmap nothing is copied at all — the pages are merely faulted in — so
//   this completes in a few milliseconds even for level 2 (~8 MB).
//   After this call the first updateScene() has full coarse coverage to show.

void LodManager::preloadTopLevels(int maxLevel)
{
    // Visita l'octree a livelli (BFS), partendo dalla radice: "frontier" è
    // l'insieme dei nodi del livello corrente, "next" quelli del livello
    // successivo (i loro figli). Ad ogni livello si risolve subito, in modo
    // sincrono e bloccante, il payload di ciascun nodo, esattamente come
    // farebbe onNodeReady() per un caricamento asincrono: con mmap "risolvere"
    // significa solo scaldarne le pagine, senza copiare nulla.
    //
    // Il costo di questo blocco dipende dal backend: con OOC1 è poco più di
    // una memcpy dall'mmap, con COPC ogni nodo va decompresso (LASzip), quindi
    // qui si paga la latenza del "primo frame". Resta comunque limitato: i
    // livelli 0..maxLevel contengono al più 1+8+64 nodi.
    std::vector<int> order;
    std::vector<int> frontier = {0};
    std::vector<int> next;
    for (int lv = 0; lv <= maxLevel && !frontier.empty(); ++lv) {
        next.clear();
        for (int idx : frontier) {
            order.push_back(idx);
            const NodeDesc& nd = cloud_->node(idx);
            for (int i = 0; i < 8; ++i)
                if (nd.childIdx[i] >= 0)
                    next.push_back(nd.childIdx[i]);
        }
        frontier = std::move(next);
    }

    // The nodes are resolved concurrently on the node-load pool, with this
    // thread taking part and waiting for all of them — it IS the blocking
    // preload the first frame waits for, but nothing says it has to be serial:
    // on a cold file each node is a read that blocks its reader (and the
    // read-ahead hint itself blocks its caller for about a millisecond per
    // node — see startPrefetch), and on a compressed backend each one is a
    // chunk to decode.
    order.erase(std::remove_if(order.begin(), order.end(),
                               [this](int idx) { return isReady(idx); }),
                order.end());
    using DataPtr = std::shared_ptr<std::vector<Point3f>>;
    std::vector<DataPtr> loaded(order.size());
    ICloudSource* cloud    = cloud_;
    const bool    zeroCopy = zeroCopy_;


    parallelFor(&nodeLoadPool_, static_cast<int>(order.size()), [&](int k) {
        const int idx = order[static_cast<size_t>(k)];
        // Read-ahead first, from the pool rather than this (UI) thread: a hint
        // can block its caller ~1 ms on some backends (see startPrefetch). For
        // OOC1 on macOS it turns the node's page-by-page faults into one read.
        cloud->prefetchNode(idx);
        if (zeroCopy) {
            // Nothing to materialise: warm the pages so the first frame does
            // not fault on them.
            warmPages(cloud->nodeDataView(idx), cloud->nodeDataCount(idx));
        } else {
            auto data = std::make_shared<std::vector<Point3f>>();
            if (cloud->loadNodeData(idx, *data) && !data->empty())
                loaded[static_cast<size_t>(k)] = std::move(data);
        }
    });

    for (size_t k = 0; k < order.size(); ++k) {
        const int idx = order[k];
        if (loaded[k]) cache_[idx] = std::move(loaded[k]);
        // kReady anche per un nodo vuoto, come fa onNodeReady():
        // "risolto" e "ha punti" sono due cose diverse, e lasciarlo
        // fuori lo farebbe ri-accodare a ogni frame da updateScene
        // per un caricamento che tornerà sempre vuoto.
        nodeState_[static_cast<size_t>(idx)] = kReady;
    }
}

// ── Async node loading ────────────────────────────────────────────────────────

// ── Read-ahead for a wave of loads ───────────────────────────────────────────
//   The pool runs a few dozen loads at a time and each blocks on its own page
//   faults, so without a hint the disk would see only that many requests out
//   of a queue up to kMaxConcurrent deep (see ICloudSource::prefetchNode).
//
//   The hints are issued from the pool, not from the caller. A read-ahead
//   request on a mapping is not free for whoever makes it: measured on this
//   project's files (macOS, madvise WILLNEED on an 800 KB node), it returns
//   after 0.8–1 ms when the pages are not mapped yet. Issued inline from
//   updateScene() that was up to a full second of UI thread — per wave of a
//   thousand nodes, exactly when the camera has just stopped and the first
//   sharp frame is due. Spread over a few pool tasks (queued ahead of the
//   loads) it costs the UI nothing, and still reaches the disk before the
//   loads that depend on it; nearest-first order is kept within each task.
void LodManager::startPrefetch()
{
    if (pendingPrefetch_.empty()) return;
    auto nodes = std::make_shared<const std::vector<int>>(std::move(pendingPrefetch_));
    pendingPrefetch_.clear();

    ICloudSource* cloud = cloud_;
    // Only the head of the wave is hinted here; every later node hints itself
    // when its load starts (enqueueLoad), so read-ahead stays at most about
    // kReadAheadDepth nodes ahead of the readers — see that constant.
    const size_t  n     = std::min<size_t>(nodes->size(), ICloudSource::kReadAheadDepth);
    const size_t  tasks = std::min<size_t>(4, n);
    for (size_t t = 0; t < tasks; ++t)
        nodeLoadPool_.start([cloud, nodes, t, tasks, n] {
            for (size_t i = t; i < n; i += tasks) cloud->prefetchNode((*nodes)[i]);
        }, /*priority=*/1);
}

// Avvia il caricamento (in background, sul thread pool di Qt) del payload
// punti di un nodo non ancora in cache. Chiamata da updateScene() per ogni
// nodo "wanted" ma non ancora pronto.
void LodManager::enqueueLoad(int nodeIdx)
{
    // Throttle: don't flood the thread pool. Nodes skipped here are re-enqueued
    // on the next updateScene() call triggered by onBatchTimeout().
    // Se sono già kMaxConcurrent (16) caricamenti in volo, questo nodo NON
    // viene accodato ora: verrà semplicemente richiesto di nuovo al prossimo
    // updateScene() (la sua area resta nel frattempo mostrata tramite
    // l'antenato-placeholder gestito in updateScene).
    if (loadingCount_ >= kMaxConcurrent) return;

    nodeState_[static_cast<size_t>(nodeIdx)] = kLoading;
    ++loadingCount_;
    ICloudSource*   cloud = cloud_;
    // The read-ahead hint for the head of the wave is issued by
    // startPrefetch(), once updateScene() has queued it — not here: see there
    // for why. Nodes past kReadAheadDepth hint themselves when their load
    // starts, keeping the read-ahead shallow (ICloudSource::kReadAheadDepth).
    const bool hintSelf = pendingPrefetch_.size() >= static_cast<size_t>(ICloudSource::kReadAheadDepth);
    pendingPrefetch_.push_back(nodeIdx);
    // Capture current density map only if density mode is active; leaf nodes
    // compute per-point densities in the same background thread as the load.
    DensityMap* dm = (colorMode_ == ColorMode::Density) ? densityMap_ : nullptr;

    using DataPtr = std::shared_ptr<std::vector<Point3f>>;
    auto* w = new QFutureWatcher<DataPtr>(this);

    // Quando il caricamento in background finisce, QFutureWatcher emette
    // "finished" sul thread UI (Qt garantisce che lo slot connesso giri sul
    // thread di this, cioè il thread principale): da qui si passa a
    // onNodeReady, che tocca cache_/nodeState_ solo dal thread giusto.
    connect(w, &QFutureWatcher<DataPtr>::finished,
            this, [this, nodeIdx, w]() {
                DataPtr data = w->result();
                w->deleteLater();
                onNodeReady(nodeIdx, data);
            });

    // Il lavoro vero e proprio, eseguito su un thread del pool: legge i punti
    // del nodo da disco/mmap (loadNodeData) e, se la modalità colore per
    // densità è attiva e il nodo è una foglia, calcola già qui la densità
    // per-punto — così quando il risultato torna al thread UI è già pronto
    // all'uso, senza bloccare mai il rendering per quel calcolo.
    const bool zeroCopy = zeroCopy_;
    // In attribute colour mode the rebuild also reads this node's attribute
    // records (a separate region of the file): warm those too, or the UI
    // thread would take their page faults in the middle of a frame.
    const OocCloud* attrWarm = (colorMode_ == ColorMode::Attribute) ? attrCloud_ : nullptr;
    // Runs on nodeLoadPool_, not the global pool: this task is dominated by
    // warmPages()'s page faults (or, in the fallback regime, loadNodeData()'s
    // blocking read), both page-fault-wait bound — see nodeLoadPool_'s
    // declaration in LodManager.h.
    w->setFuture(QtConcurrent::run(&nodeLoadPool_, [cloud, nodeIdx, dm, zeroCopy, attrWarm, hintSelf]() -> DataPtr {
        if (hintSelf) cloud->prefetchNode(nodeIdx);
        if (attrWarm) {
            if (const uint8_t* recs = attrWarm->nodeAttrView(nodeIdx))
                warmBytes(recs, static_cast<size_t>(attrWarm->nodeAttrBytes(nodeIdx)));
        }
        if (zeroCopy) {
            // No materialisation: the payload is already in the mapping, in
            // the runtime layout. All this task owes the UI thread is resident
            // pages — and the per-point density, if that mode is on.
            const Point3f* view = cloud->nodeDataView(nodeIdx);
            const uint32_t n    = cloud->nodeDataCount(nodeIdx);
            warmPages(view, n);
            if (dm && view && n && cloud->node(nodeIdx).childMask == 0) {
                const NodeDesc& nd = cloud->node(nodeIdx);
                dm->computeLeafPoints(nodeIdx, view, n, nd.bmin, nd.bmax);
            }
            return nullptr;   // onNodeReady() marks the node ready regardless
        }

        auto data = std::make_shared<std::vector<Point3f>>();
        cloud->loadNodeData(nodeIdx, *data);
        // For leaf nodes in density mode: compute per-point density while still
        // on the background thread so the main thread is never blocked.
        if (dm && !data->empty() && cloud->node(nodeIdx).childMask == 0) {
            const NodeDesc& nd = cloud->node(nodeIdx);
            dm->computeLeafPoints(nodeIdx, data->data(),
                                   static_cast<uint32_t>(data->size()),
                                   nd.bmin, nd.bmax);
        }
        return data;
    }));
}

// Chiamato (sul thread UI) quando un caricamento asincrono avviato da
// enqueueLoad è terminato: registra il nodo come pronto ma NON ridisegna
// subito (vedi batchTimer_ nel costruttore).
void LodManager::onNodeReady(int nodeIdx,
                              std::shared_ptr<std::vector<Point3f>> data)
{
    if (nodeState_[static_cast<size_t>(nodeIdx)] == kLoading) --loadingCount_;

    // In the zero-copy regime `data` is always null: the task materialised
    // nothing, it only warmed the pages. Nothing to store.
    if (data && !data->empty()) {
        cache_[nodeIdx] = data;
    }
    // A node that came back with no drawable data is still RESOLVED: mark it
    // ready (with no cache entry) rather than leaving it unresolved.
    // Altrimenti updateScene continuerebbe a richiederlo ad ogni frame, e —
    // cosa peggiore — a mostrare al suo posto l'antenato grossolano: quella
    // sotto-area resterebbe visibilmente più rada delle vicine per sempre.
    // rebuildCloud salta i nodi per cui nodePoints() non rende punti, quindi un
    // nodo davvero vuoto (questo octree ne ha) semplicemente non disegna nulla,
    // che è corretto: nel suo volume non ci sono punti.
    nodeState_[static_cast<size_t>(nodeIdx)] = kReady;

    // Il timer va riarmato SEMPRE, anche quando non è arrivato nulla di
    // disegnabile. È il timer che richiama updateScene(), ed è updateScene()
    // a ri-accodare i nodi che enqueueLoad() aveva scartato per il tetto di
    // kMaxConcurrent caricamenti in volo. Uscire prima di qui — come si
    // faceva sul ramo "data vuoto" — spezza quella catena: se l'ultimo
    // caricamento in volo torna vuoto, nessuno richiama più updateScene, i
    // nodi scartati non vengono mai richiesti e le loro tile restano ferme
    // sull'antenato grossolano finché non si muove la camera (che rigenera
    // l'evento). È esattamente il sintomo "una tile meno densa delle vicine
    // che spostando la scena scompare".
    //
    // Quando questo era l'ultimo caricamento in volo non c'è più niente da
    // aspettare: si mostra il risultato appena lo consente la distanza minima
    // dal refresh precedente, invece di lasciar scadere l'intero intervallo.
    int wait = batchIntervalMs_;
    if (loadingCount_ == 0) {
        const qint64 since = batchClock_.isValid() ? batchClock_.elapsed()
                                                   : qint64{batchIntervalMs_};
        wait = static_cast<int>(std::clamp<qint64>(batchIntervalMs_ - since, 0, batchIntervalMs_));
    }
    if (!batchTimer_->isActive() || batchTimer_->remainingTime() > wait)
        batchTimer_->start(wait);
}

// Scade batchTimer_ (16ms dopo il primo nodo arrivato in un batch): a questo
// punto si richiama updateScene(), che rivaluta la selezione e — trovando
// ora questi nodi pronti — li sostituirà ai placeholder-antenati usati
// fino a questo momento, poi si chiede a VTK di ridisegnare.
//
// L'intervallo fra un refresh e il successivo si adatta a quanto il refresh
// stesso è costato: a budget alto ricostruire e ridisegnare può richiedere più
// dei 16 ms di base, e farlo a ripetizione mentre una vista si sta ancora
// caricando non lascerebbe al thread della UI il tempo di servire l'input
// (un nuovo drag partirebbe a scatti). Tenendo l'intervallo ad almeno il
// doppio del costo, il refinement occupa al più un terzo del thread.
void LodManager::onBatchTimeout()
{
    QElapsedTimer cost;
    cost.start();
    updateScene();
    renderer_->GetRenderWindow()->Render();
    batchIntervalMs_ = static_cast<int>(
        std::clamp<qint64>(cost.elapsed() * 2, kBatchMinMs, kBatchMaxMs));
    batchClock_.start();
}

// ── Color mode ───────────────────────────────────────────────────────────────
//
//   When switching to Density mode, leaf nodes already in cache must have their
//   per-point densities computed.  We do this in a single background task so the
//   main thread is never blocked.  When the task finishes, a forced rebuild picks
//   up the new per-point data.

// Cambia la modalità colore (RGB originale vs mappa di densità). Non
// ridisegna direttamente: azzera la firma per forzare updateScene() a
// considerare "cambiato" l'insieme visibile al prossimo giro e quindi a
// richiamare rebuildCloud() (che userà colorMode_ per scegliere i colori).
void LodManager::setColorMode(ColorMode m, DensityMap* dm)
{
    colorMode_  = m;
    densityMap_ = dm;
    lastSignature_.clear();

    if (m != ColorMode::Density || !dm) return;
    // ── Density-only warm-up below; every other mode returns above ───────────

    // Collect already-resolved leaf nodes that don't have per-point data yet.
    // Iterating the resolved nodes rather than cache_ covers both regimes: in the zero-copy
    // one cache_ is empty by design, and iterating it would silently find no
    // work to do — leaving every visible leaf on the coarse per-node colour.
    //
    // The job carries the shared_ptr in the fallback regime purely to keep the
    // buffer alive for the duration of the task; in the zero-copy regime it is
    // null and the task reads the mapping, which outlives the task anyway.
    using Job = std::pair<int, std::shared_ptr<std::vector<Point3f>>>;
    std::vector<Job> jobs;
    for (int nodeIdx = 0; nodeIdx < cloud_->nodeCount(); ++nodeIdx) {
        if (!isReady(nodeIdx))                       continue;   // not resolved yet
        if (cloud_->node(nodeIdx).childMask != 0)    continue;   // not a leaf
        if (dm->pointDensities(nodeIdx))             continue;   // already done
        if (zeroCopy_) {
            if (cloud_->nodeDataCount(nodeIdx) == 0) continue;
            jobs.emplace_back(nodeIdx, nullptr);
        } else {
            auto it = cache_.find(nodeIdx);
            if (it == cache_.end() || it->second->empty()) continue;
            jobs.emplace_back(nodeIdx, it->second);
        }
    }
    if (jobs.empty()) return;

    DensityMap* dmPtr = dm;
    ICloudSource*   cloud = cloud_;   // outlives the background task (see openCloud)
    const bool zeroCopy = zeroCopy_;
    auto* w = new QFutureWatcher<void>(this);
    connect(w, &QFutureWatcher<void>::finished, this, [this, w]() {
        w->deleteLater();
        lastSignature_.clear();
        updateScene();
        renderer_->GetRenderWindow()->Render();
    });
    w->setFuture(QtConcurrent::run([jobs = std::move(jobs), dmPtr, cloud, zeroCopy]() {
        for (auto& [nodeIdx, data] : jobs) {
            const NodeDesc& nd = cloud->node(nodeIdx);
            const Point3f* pts = zeroCopy ? cloud->nodeDataView(nodeIdx)
                                          : data->data();
            const uint32_t n   = zeroCopy ? cloud->nodeDataCount(nodeIdx)
                                          : static_cast<uint32_t>(data->size());
            if (pts && n) dmPtr->computeLeafPoints(nodeIdx, pts, n, nd.bmin, nd.bmax);
        }
    }));
}

// Unlike Density, an attribute field needs no warm-up pass: it is decoded
// straight out of the archive record already resident for every resolved
// node (mmap, same as the points themselves), so there is nothing to
// precompute in the background before the next rebuild can use it.
void LodManager::setAttributeColorMode(AttrField field)
{
    colorMode_ = ColorMode::Attribute;
    attrField_ = field;
    lastSignature_.clear();
}

// ── Data access (for lasso highlight in MainWindow) ──────────────────────────

// Accesso di sola lettura ai punti già in cache di un nodo (usato da
// MainWindow per costruire l'evidenziazione del lazo): nullptr se il nodo
// non è (ancora) tra quelli caricati da questo LodManager.
const Point3f* LodManager::getNodeData(int nodeIdx, uint32_t& countOut) const
{
    return nodePoints(nodeIdx, countOut);
}

// ── nodePoints / nodeHasPoints ───────────────────────────────────────────────
//
//   The single place that knows which of the two regimes (see LodManager.h) is
//   active. In the zero-copy regime the payload is never copied anywhere: the
//   pointer goes straight into the memory map, and the only thing the loader
//   ever did was make sure those pages are resident.

const Point3f* LodManager::nodePoints(int nodeIdx, uint32_t& countOut) const
{
    countOut = 0;

    if (zeroCopy_) {
        // nodeState_ is the authority on whether the pages have been warmed. The
        // view itself would be readable at any time, but reading it before the
        // background task has faulted it in would stall the UI thread on page
        // faults — exactly what the async load exists to avoid.
        if (nodeIdx < 0 || nodeIdx >= static_cast<int>(nodeState_.size())
            || !isReady(nodeIdx)) return nullptr;
        if (const Point3f* v = cloud_->nodeDataView(nodeIdx)) {
            countOut = cloud_->nodeDataCount(nodeIdx);
            return countOut ? v : nullptr;
        }
        // Mapping vanished under us (should not happen): fall through to the
        // cache rather than dropping the node from the frame.
    }

    auto it = cache_.find(nodeIdx);
    if (it == cache_.end() || it->second->empty()) return nullptr;
    countOut = static_cast<uint32_t>(it->second->size());
    return it->second->data();
}

bool LodManager::nodeHasPoints(int nodeIdx) const
{
    if (zeroCopy_)
        return isReady(nodeIdx) && cloud_->nodeDataCount(nodeIdx) > 0;

    auto it = cache_.find(nodeIdx);
    return it != cache_.end() && !it->second->empty();
}
