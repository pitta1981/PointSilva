#include "LodManager.h"
#include "CloudReader.h"
#include <vtkRenderer.h>
#include <vtkCamera.h>
#include <vtkMath.h>
#include <vtkRenderWindow.h>
#include <vtkPoints.h>
#include <vtkCellArray.h>
#include <vtkPolyData.h>
#include <vtkFloatArray.h>
#include <vtkIdTypeArray.h>
#include <vtkUnsignedCharArray.h>
#include <vtkPointData.h>
#include <vtkPolyDataMapper.h>
#include <vtkActor.h>
#include <vtkProperty.h>
#include <QtConcurrent/QtConcurrent>
#include <QFutureWatcher>
#include <algorithm>
#include <climits>
#include <cmath>
#include <numeric>
#include <queue>

static constexpr float   kInteractSseMul  = 8.0f;
static constexpr int     kMaxConcurrent   = 16;         // max parallel async loads

// ── Still-mode point budget: sizing ─────────────────────────────────────────
//   Bounds for both the user-configurable value and the RAM-derived default.
static constexpr int64_t kMinStillBudget      = 2'000'000;
static constexpr int64_t kMaxStillBudget      = 100'000'000;
static constexpr int64_t kFallbackStillBudget = 5'000'000;  // used if the OS memory query fails
// Fraction of *available* (not total) RAM devoted to the rendered point
// budget. Left generous headroom for the OS, other apps, the GPU driver's
// own copy of the buffers, and the fact that LodManager's node cache_ keeps
// growing as the user pans around (it isn't bounded by this budget).
static constexpr double  kStillBudgetMemFraction   = 0.15;
// Rough worst-case bytes per rendered point: 3 floats (coords) + 3 uchar
// (colour) + 1 vtkIdType (cell connectivity) ≈ 23 B, plus the raw Point3f
// copy LodManager keeps in cache_ (16 B) and some slack for STL/VTK overhead.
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
}

// ── Construction / destruction ───────────────────────────────────────────────

LodManager::LodManager(OocCloud* cloud, vtkRenderer* renderer, QObject* parent)
    : QObject(parent), cloud_(cloud), renderer_(renderer)
{
    // mapper_ + actor_ sono UNICI per tutta la vita del LodManager: non se ne
    // crea uno nuovo ad ogni frame, si aggiorna solo il vtkPolyData che il
    // mapper riceve (vedi rebuildCloud). Questo è ciò che permette di
    // disegnare l'intera nuvola visibile con una sola draw call.
    mapper_ = vtkSmartPointer<vtkPolyDataMapper>::New();
    mapper_->SetScalarVisibility(true);
    mapper_->SetColorModeToDirectScalars();   // i colori RGB per punto vengono usati così come sono, senza mappatura tramite lookup table

    actor_ = vtkSmartPointer<vtkActor>::New();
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
    batchTimer_->setInterval(16);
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
// QUESTO frame, quali nodi dell'octree disegnare e con quale livello di
// dettaglio. È organizzata in 3 passi: (1) scegliere i nodi ideali in base
// a camera/budget, (2) capire quali di quelli sono già disponibili in
// cache e quali vanno caricati al volo, (3) ricostruire l'actor VTK solo
// se l'insieme di nodi da mostrare è davvero cambiato rispetto al frame
// precedente.
void LodManager::updateScene()
{
    // ── Setup: camera, viewport, frustum ─────────────────────────────────────
    auto* cam  = renderer_->GetActiveCamera();
    int*  vwsz = renderer_->GetRenderWindow()->GetSize();
    float vpH  = static_cast<float>(vwsz[1]);
    float vpW  = static_cast<float>(vwsz[0]);
    double aspect = (vpH > 0.0f) ? static_cast<double>(vpW) / vpH : 1.0;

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
    {
        const float* gb0 = cloud_->globalBmin();
        const float* gb1 = cloud_->globalBmax();
        renderer_->ResetCameraClippingRange(
            gb0[0], gb1[0], gb0[1], gb1[1], gb0[2], gb1[2]);
    }

    double camPos[3];
    cam->GetPosition(camPos);

    // I 6 piani del frustum di vista (in coordinate mondo): serviranno a
    // scartare subito i nodi dell'octree completamente fuori dall'inquadratura.
    double frustumPlanes[24];
    cam->GetFrustumPlanes(aspect, frustumPlanes);

    // focalPx converte l'angolo di campo (FOV) della camera in una "distanza
    // focale" espressa in pixel: serve più sotto (projectedDiamPx) per
    // stimare quanto grande apparirebbe UN nodo sullo schermo, in pixel,
    // conoscendo solo la sua distanza dalla camera e la sua dimensione reale.
    double fovY_rad = vtkMath::RadiansFromDegrees(cam->GetViewAngle());
    double focalPx  = vpH / (2.0 * std::tan(fovY_rad * 0.5));

    // ── Parametri di qualità/budget, diversi se si sta trascinando la camera ─
    // effSse: soglia di errore in pixel oltre la quale un nodo va raffinato.
    // Durante il drag si moltiplica per kInteractSseMul (8x): soglia più
    // permissiva → meno nodi raffinati → meno punti → più fluido.
    // budget: tetto massimo di punti totali da disegnare in questo frame.
    // Durante il drag è molto più basso (interactBudget_ vs stillBudget_):
    // idem, per restare fluidi. Entrambi configurabili (vedi setStillBudget).
    float   effSse  = baseSse_ * (interacting_ ? kInteractSseMul : 1.0f);
    int64_t budget  = interacting_ ? interactBudget_ : stillBudget_;

    // ── 1. Greedy SSE selection → wanted node list (full coverage ≤ budget) ──
    // Qui si decide, in astratto (senza guardare cosa è già in RAM), QUALI
    // nodi dell'octree sarebbe ideale mostrare per la camera attuale: parte
    // dalla radice e la raffina finché il dettaglio (screen-space-error) è
    // sufficiente o il budget di punti si esaurirebbe (vedi selectNodes sotto).
    std::vector<int> wanted;
    selectNodes(frustumPlanes, camPos[0], camPos[1], camPos[2],
                focalPx, effSse, budget, wanted);

    // ── 2. Build renderable set with ancestor fallback ────────────────────────
    //
    //   For each wanted node:
    //   • If already cached → show it at target LOD.
    //   • If not cached     → enqueue its load AND show its nearest cached
    //                         ancestor as a coarse placeholder.
    //   This guarantees full cloud coverage from frame 1 (top levels are
    //   preloaded in the constructor) and progressively refines as loads arrive.
    //
    // "wanted" è la lista IDEALE, ma alcuni di quei nodi potrebbero non
    // essere ancora in cache (mai caricati prima, es. appena inquadrati per
    // la prima volta): per quei nodi si avvia un caricamento in background
    // (enqueueLoad) MA nel frattempo si mostra comunque qualcosa — il primo
    // antenato nell'albero (padre, nonno, ...) che risulta già in cache. Così
    // non si vedono mai buchi: nel peggiore dei casi si vede una versione più
    // grossolana (meno punti, area più ampia) finché il caricamento non finisce.
    std::unordered_set<int> renderableSet;
    renderableSet.reserve(wanted.size() * 2);

    for (int idx : wanted) {
        if (ready_.count(idx)) {
            // Già in cache: si può mostrare esattamente il nodo desiderato.
            renderableSet.insert(idx);
        } else {
            // Walk up the tree to find the finest cached ancestor
            // Risale l'albero (parentOf) finché non trova un antenato già
            // pronto: quell'antenato copre la STESSA area di idx (più ampia,
            // essendo un livello sopra) e viene mostrato come ripiego.
            int anc = cloud_->parentOf(idx);
            while (anc >= 0 && !ready_.count(anc))
                anc = cloud_->parentOf(anc);
            if (anc >= 0) renderableSet.insert(anc);

            // Avvia il caricamento asincrono del nodo desiderato, se non è
            // già in corso: quando arriverà (onNodeReady) sostituirà
            // l'antenato-placeholder con il dettaglio vero.
            if (!loading_.count(idx))
                enqueueLoad(idx);
        }
    }

    std::vector<int> renderable(renderableSet.begin(), renderableSet.end());
    std::sort(renderable.begin(), renderable.end());   // ordina per confrontare con lastRendered_ sotto

    // ── 3. Rebuild only when the renderable set changed ──────────────────────
    // Ricostruire il vtkPolyData (rebuildCloud) ha un costo non banale: lo si
    // fa solo se l'insieme di nodi da mostrare è EFFETTIVAMENTE cambiato
    // rispetto al frame precedente (stesso identico set → nessun lavoro).
    if (renderable == lastRendered_) return;
    lastRendered_ = renderable;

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
    rebuildCloud(renderable);

    if (!actorInScene_) {
        renderer_->AddActor(actor_);
        actorInScene_ = true;
    }
    // Statistiche mostrate nella status bar (non influenzano il rendering).
    visibleCount_ = static_cast<int>(renderable.size());
    visiblePoints_ = 0;
    for (int idx : renderable)
        visiblePoints_ += static_cast<int>(cloud_->node(idx).pointCount);

    // Overlay diagnostico della struttura dell'octree: si ricostruisce solo
    // qui, cioè solo quando l'insieme dei nodi disegnati è cambiato, così
    // durante un drag che non cambia la selezione non costa nulla.
    if (showBoxes_) rebuildBoxes(renderable, frustumPlanes);
}

// ── Greedy screen-space-error node selection ─────────────────────────────────
//
//   Maintains a working set of nodes that ALWAYS tiles the entire visible
//   volume.  It starts as {root} and is refined greedily:
//
//     repeat:
//       pop the node with the LARGEST projected on-screen diameter
//       if it is a leaf or already accurate enough  → leave it (final)
//       gather its children that intersect the frustum
//       if replacing the node with those children still fits the budget
//            → do the swap (same space, more detail)  and re-queue the children
//       else → leave the node coarse (final)
//
//   Because every refinement replaces a node only with children that cover the
//   same space, the set never develops a hole — the whole model stays visible.
//   Because a refinement is only committed when the running point total stays
//   ≤ budget, the result never overflows the downstream rebuild cap, so no
//   region is ever dropped by a point-count truncation.  Detail is spent on the
//   biggest on-screen nodes first, independent of octree/traversal order, so
//   no corner (e.g. top-right) is ever starved.

void LodManager::selectNodes(const double frustumPlanes[24],
                              double camX, double camY, double camZ,
                              double focalPx, float effSse, int64_t budget,
                              std::vector<int>& wanted)
{
    // Se la radice stessa non è nel frustum, l'intera nuvola è fuori
    // dall'inquadratura: niente da mostrare, si esce subito.
    const NodeDesc& root = cloud_->node(0);
    if (!inFrustum(root.bmin, root.bmax, frustumPlanes)) return;  // nothing visible

    // Coda a priorità (max-heap) ordinata per "quanto è grande il nodo sullo
    // schermo, in pixel" (projPx): si processa sempre per primo il nodo più
    // grande a video, così il dettaglio va prima dove serve di più (un nodo
    // vicino/grande consuma budget di punti anche se contiene poca info reale,
    // mentre uno piccolo/lontano può restare grossolano senza che si noti).
    struct Item { float projPx; int idx; };
    struct Less { bool operator()(const Item& a, const Item& b) const {
        return a.projPx < b.projPx;            // max-heap: largest projPx on top
    }};
    std::priority_queue<Item, std::vector<Item>, Less> pq;

    // Working set = nodes currently chosen to render.  A node leaves the set
    // only when it is refined into its children.
    // "chosen" è lo stato corrente della selezione: all'inizio è solo {radice}
    // (copertura totale, massimo grossolana) e viene via via raffinato.
    // "used" tiene il conto dei punti totali che la selezione corrente
    // costerebbe se disegnata: mai superiore a "budget".
    std::unordered_set<int> chosen;
    chosen.reserve(2048);

    int64_t used = static_cast<int64_t>(root.pointCount);
    chosen.insert(0);
    pq.push({ projectedDiamPx(root.bmin, root.bmax, camX, camY, camZ, focalPx), 0 });

    // Ciclo greedy: ad ogni iterazione si estrae il nodo attualmente più
    // grande a schermo e si decide se "va bene così" (rimane nella selezione
    // finale) oppure se conviene sostituirlo con i suoi figli (più dettaglio,
    // stessa area coperta).
    while (!pq.empty()) {
        Item it = pq.top(); pq.pop();
        const NodeDesc& nd = cloud_->node(it.idx);

        // Due motivi per NON raffinare oltre questo nodo:
        // 1) è una foglia (childMask==0): non ha figli, non si può scendere oltre.
        // 2) è già "abbastanza preciso": il suo ingombro a schermo (projPx) è
        //    sotto la soglia di errore accettabile (effSse, in pixel) — sotto
        //    quella soglia la differenza visiva tra nodo grezzo e raffinato
        //    sarebbe impercettibile, quindi non vale la pena spendere altri punti.
        bool isLeaf = (nd.childMask == 0);
        if (isLeaf || it.projPx <= effSse)
            continue;                          // accurate enough → keep as final

        // Gather in-frustum children and their combined point cost.
        // Si guarda SOLO agli otto figli, e tra questi si scartano subito
        // quelli completamente fuori dall'inquadratura (inFrustum): non ha
        // senso spendere budget per raffinare qualcosa che la camera non vede.
        int  kids[8]; int nk = 0;
        int64_t kidsPts = 0;
        for (int i = 0; i < 8; ++i) {
            if (nd.childIdx[i] < 0) continue;
            const NodeDesc& cn = cloud_->node(nd.childIdx[i]);
            if (inFrustum(cn.bmin, cn.bmax, frustumPlanes)) {
                kids[nk++] = nd.childIdx[i];
                kidsPts += static_cast<int64_t>(cn.pointCount);
            }
        }
        if (nk == 0) continue;                 // no visible children → keep parent

        // Budget test: swapping the parent's subsample for its children.
        // Sostituire questo nodo con i suoi figli cambierebbe il totale punti
        // di (punti dei figli - punti di questo nodo, che verrebbe rimosso).
        // Se il nuovo totale supererebbe il budget, si rinuncia: il nodo
        // resta così com'è (più grossolano ma dentro budget). Questo è ciò
        // che garantisce che il conteggio finale non sfori MAI il budget.
        if (used - static_cast<int64_t>(nd.pointCount) + kidsPts > budget)
            continue;                          // can't afford → keep parent coarse

        // Commit the refinement.
        // Si può permettersi il raffinamento: il nodo padre esce dalla
        // selezione finale, i suoi figli (che coprono la STESSA area, solo
        // con più dettaglio) entrano al suo posto e vengono rimessi in coda
        // per essere eventualmente raffinati ulteriormente al prossimo giro.
        chosen.erase(it.idx);
        used += kidsPts - static_cast<int64_t>(nd.pointCount);
        for (int j = 0; j < nk; ++j) {
            const NodeDesc& cn = cloud_->node(kids[j]);
            chosen.insert(kids[j]);
            pq.push({ projectedDiamPx(cn.bmin, cn.bmax, camX, camY, camZ, focalPx),
                      kids[j] });
        }
    }

    // "chosen" alla fine del ciclo è la selezione definitiva per questo
    // frame: copre tutto il volume visibile (nessun buco, ogni area ha
    // ALMENO il suo nodo più grossolano) e non sfora il budget di punti.
    wanted.assign(chosen.begin(), chosen.end());
}

// ── Geometry helpers ─────────────────────────────────────────────────────────

// Stima quanto grande apparirebbe, IN PIXEL sullo schermo, il diametro della
// sfera che racchiude la bbox del nodo, vista dalla camera in (cx,cy,cz).
// È la metrica di "screen-space error" confrontata con effSse in selectNodes:
// più il nodo è grande/vicino, più alto è projPx, prima viene raffinato.
float LodManager::projectedDiamPx(const float* bmin, const float* bmax,
                                    double cx, double cy, double cz,
                                    double focalPx) const
{
    // r = raggio della sfera che contiene la bbox (metà della diagonale 3D).
    float dx = bmax[0]-bmin[0], dy = bmax[1]-bmin[1], dz = bmax[2]-bmin[2];
    float r  = std::sqrt(dx*dx + dy*dy + dz*dz) * 0.5f;

    // d = distanza dalla camera al centro della bbox.
    float bcx = (bmin[0]+bmax[0]) * 0.5f;
    float bcy = (bmin[1]+bmax[1]) * 0.5f;
    float bcz = (bmin[2]+bmax[2]) * 0.5f;
    float d = std::sqrt(static_cast<float>(
        (bcx-cx)*(bcx-cx) + (bcy-cy)*(bcy-cy) + (bcz-cz)*(bcz-cz)));

    if (d < 1e-6f) return 1e6f;   // camera praticamente dentro il nodo: trattalo come "enorme" a schermo (va sempre raffinato)
    // Proiezione prospettica standard: dimensione_a_schermo ≈ (dimensione_reale / distanza) × focale.
    // Il fattore ×2 converte il raggio r in un diametro.
    return (r / d) * static_cast<float>(focalPx) * 2.0f;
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

// ── Single-actor cloud rebuild ────────────────────────────────────────────────
//
//   Merges all `nodes` from the raw cache into a single vtkPolyData.
//   Uses a poly-vertex cell (one cell, N point IDs) instead of N single-point
//   cells to minimize cell-array overhead.
//
//   When a PointMask is active, hidden points are skipped and labeled points
//   are rendered with the label colour instead of the original RGB.
//   Two passes are needed: the first counts visible points (metadata in RAM,
//   no extra I/O), the second fills the VTK arrays.

// rebuildCloud() prende l'insieme di nodi scelti da updateScene() (quelli
// già in cache) e li fonde in UN'UNICA geometria VTK (un vtkPolyData) da
// dare in pasto al mapper_ unico creato nel costruttore. È qui che la
// PointMask entra in gioco per l'ultima volta: i punti nascosti dall'utente
// vengono scartati proprio in questo passaggio, prima ancora di toccare la GPU.
void LodManager::rebuildCloud(const std::vector<int>& nodes)
{
    static constexpr size_t kMaxRebuildPts = 10'000'000;

    // ── Pass A: count visible (non-hidden) points and build `safe` list ───────
    // Prima passata, solo sui metadati (nessuna copia di punti ancora): per
    // ogni nodo si conta quanti punti sarebbero EFFETTIVAMENTE visibili
    // (escludendo quelli marcati "hidden" dalla maschera) e si accumula un
    // totale. Se aggiungere un nodo sforerebbe kMaxRebuildPts (tetto di
    // sicurezza indipendente dal budget di selectNodes, per non mandare in
    // crisi la GPU/VTK con array giganteschi) ci si ferma: quel nodo e i
    // successivi vengono semplicemente non disegnati in questo rebuild.
    size_t total = 0;
    std::vector<int> safe;
    safe.reserve(nodes.size());

    for (int idx : nodes) {
        auto it = cache_.find(idx);
        if (it == cache_.end()) continue;   // non ancora caricato: skip (verrà mostrato l'antenato, gestito a monte in updateScene)

        size_t n = it->second->size();

        if (pointMask_ && pointMask_->nodeHasFlags(idx)) {
            // Questo nodo ha almeno un punto mascherato: bisogna contare uno
            // per uno quelli NON nascosti, invece di usare semplicemente
            // it->second->size().
            size_t vis = 0;
            for (uint32_t j = 0; j < static_cast<uint32_t>(n); ++j)
                if (!(pointMask_->getFlag(idx, j) & kFlagHidden)) ++vis;
            n = vis;
        }

        if (total + n > kMaxRebuildPts) break;
        safe.push_back(idx);
        total += n;
    }
    if (total == 0) return;   // tutto nascosto/vuoto: niente da disegnare

    const vtkIdType vn = static_cast<vtkIdType>(total);

    // ── Allocate VTK arrays ───────────────────────────────────────────────────
    // Sapendo già l'esatto numero di punti visibili (total, dalla pass A), gli
    // array VTK per coordinate e colori vengono allocati UNA VOLTA alla
    // dimensione finale: niente riallocazioni/push_back durante il riempimento.
    auto coordArr = vtkSmartPointer<vtkFloatArray>::New();
    coordArr->SetNumberOfComponents(3);
    coordArr->SetNumberOfTuples(vn);
    float* cp = coordArr->GetPointer(0);   // puntatore grezzo: si scrive direttamente nel buffer di VTK, senza passaggi intermedi

    auto colArr = vtkSmartPointer<vtkUnsignedCharArray>::New();
    colArr->SetNumberOfComponents(3);
    colArr->SetName("Colors");
    colArr->SetNumberOfTuples(vn);
    unsigned char* rp = colArr->GetPointer(0);

    // ── Pass B: fill arrays, honouring mask and colour mode ───────────────────
    // Seconda passata: qui si copiano davvero i punti (quelli non nascosti)
    // nei due array, decidendo il colore di ciascuno in base alla priorità:
    // etichetta (label) > mappa di densità > colore RGB originale del punto.
    const bool densMode = (colorMode_ == ColorMode::Density && densityMap_);

    for (int idx : safe) {
        const auto& pts     = *cache_.at(idx);
        const bool hasMask  = pointMask_ && pointMask_->nodeHasFlags(idx);

        // Per-node density colour (used when per-point data not yet available).
        // Colore "di riserva" per l'intero nodo (usato finché la densità
        // per-singolo-punto non è stata ancora calcolata in background).
        std::array<uint8_t,3> nodeCol{};
        const std::vector<float>* ppd = nullptr;
        if (densMode) {
            ppd     = densityMap_->pointDensities(idx);
            nodeCol = densityMap_->colorize(densityMap_->densityForNode(idx));
        }

        for (size_t j = 0; j < pts.size(); ++j) {
            uint8_t flag = hasMask
                           ? pointMask_->getFlag(idx, static_cast<uint32_t>(j))
                           : 0u;

            // Il punto nascosto viene semplicemente saltato: non finisce mai
            // negli array VTK, quindi non arriva alla GPU e non viene
            // disegnato (non è un trucco di trasparenza: proprio non esiste
            // nella geometria di questo frame).
            if (flag & kFlagHidden) continue;

            const Point3f& p = pts[j];
            *cp++ = p.x; *cp++ = p.y; *cp++ = p.z;

            if (flag & kFlagHasLabel) {
                // Label colour overrides everything else.
                // Un punto etichettato dall'utente (bottone "Label…") mostra
                // sempre il colore dell'etichetta, a prescindere dalla modalità.
                const LabelDef& ld = pointMask_->label(flagLabelId(flag));
                *rp++ = ld.r; *rp++ = ld.g; *rp++ = ld.b;
            } else if (densMode) {
                // Colore per densità: usa il valore per-punto se già
                // calcolato (ppd), altrimenti il colore medio del nodo intero.
                std::array<uint8_t,3> col = ppd
                    ? densityMap_->colorize((*ppd)[j])
                    : nodeCol;
                *rp++ = col[0]; *rp++ = col[1]; *rp++ = col[2];
            } else {
                // Caso normale: il colore RGB originale letto dal file sorgente.
                *rp++ = p.r; *rp++ = p.g; *rp++ = p.b;
            }
        }
    }

    // ── vtkPoints (zero-copy hand-off) ────────────────────────────────────────
    // Gli array riempiti sopra vengono passati a vtkPoints per riferimento
    // (nessuna copia): coordArr è già nel formato che VTK si aspetta.
    auto vpts = vtkSmartPointer<vtkPoints>::New();
    vpts->SetData(coordArr);

    // ── Single poly-vertex cell: offsets=[0,N], connectivity=[0..N-1] ─────────
    // Invece di creare N "celle punto" separate (N piccoli oggetti, overhead
    // enorme su milioni di punti), si crea UNA sola cella "poly-vertex" che
    // dice a VTK "disegna i punti con indice 0,1,2,...,N-1 come singoli
    // vertici": stesso risultato visivo, frazione del costo.
    auto conn = vtkSmartPointer<vtkIdTypeArray>::New();
    conn->SetNumberOfTuples(vn);
    std::iota(conn->GetPointer(0), conn->GetPointer(0) + vn, vtkIdType(0));

    auto offsets = vtkSmartPointer<vtkIdTypeArray>::New();
    offsets->SetNumberOfTuples(2);
    offsets->SetValue(0, 0);
    offsets->SetValue(1, vn);

    auto verts = vtkSmartPointer<vtkCellArray>::New();
    verts->SetData(offsets, conn);

    // Geometria finale: punti + la cella poly-vertex + i colori per punto.
    auto poly = vtkSmartPointer<vtkPolyData>::New();
    poly->SetPoints(vpts);
    poly->SetVerts(verts);
    poly->GetPointData()->SetScalars(colArr);

    // Sostituisce l'input del mapper_ (sempre lo stesso oggetto, creato nel
    // costruttore): al prossimo Render() la GPU disegnerà questa nuova
    // geometria al posto della precedente.
    mapper_->SetInputData(poly);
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
// nodo interno tiene INTERNAL_MAX punti su milioni nel suo sottoalbero), e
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
    lastRendered_.clear();
}

void LodManager::clearBoxes()
{
    if (boxesInScene_) {
        renderer_->RemoveActor(boxActor_);
        boxesInScene_ = false;
    }
    boxStats_ = BoxStats{};
}

void LodManager::rebuildBoxes(const std::vector<int>& rendered,
                              const double frustumPlanes[24])
{
    ensureSubtreeTotals();
    const int n = cloud_->nodeCount();

    // ── 1. Punti realmente a schermo dentro il volume di ogni nodo ────────────
    // Ogni nodo disegnato contribuisce i propri punti a sé stesso e a TUTTI i
    // suoi antenati (i punti stanno fisicamente dentro le loro bbox). Ogni
    // punto appartiene a un solo nodo, quindi non ci sono doppi conteggi.
    shownScratch_.assign(n, 0);
    std::unordered_set<int> renderedSet(rendered.begin(), rendered.end());
    for (int idx : rendered) {
        const int64_t pc = static_cast<int64_t>(cloud_->node(idx).pointCount);
        for (int a = idx; a >= 0; a = cloud_->parentOf(a))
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
    lastRendered_.clear();   // force rebuild on next updateScene()
}

void LodManager::maskChanged()
{
    lastRendered_.clear();   // force rebuild on next updateScene()
}

// ── Top-level synchronous preload ────────────────────────────────────────────
//
//   Loads octree levels 0..maxLevel on the calling thread.
//   With mmap each loadNodeData is just a memcpy from the OS page cache, so
//   this completes in a few milliseconds even for level 2 (~8 MB).
//   After this call the first updateScene() has full coarse coverage to show.

void LodManager::preloadTopLevels(int maxLevel)
{
    // Visita l'octree a livelli (BFS), partendo dalla radice: "frontier" è
    // l'insieme dei nodi del livello corrente, "next" quelli del livello
    // successivo (i loro figli). Ad ogni livello si carica subito (in modo
    // sincrono e bloccante: loadNodeData è economico grazie all'mmap) il
    // payload di ciascun nodo e lo si mette in cache_/ready_, esattamente
    // come farebbe onNodeReady() per un caricamento asincrono.
    std::vector<int> frontier = {0};
    std::vector<int> next;
    for (int lv = 0; lv <= maxLevel && !frontier.empty(); ++lv) {
        next.clear();
        for (int idx : frontier) {
            if (!cache_.count(idx)) {
                auto data = std::make_shared<std::vector<Point3f>>();
                if (cloud_->loadNodeData(idx, *data) && !data->empty()) {
                    cache_[idx] = data;
                    ready_.insert(idx);
                }
            }
            const NodeDesc& nd = cloud_->node(idx);
            for (int i = 0; i < 8; ++i)
                if (nd.childIdx[i] >= 0)
                    next.push_back(nd.childIdx[i]);
        }
        frontier = std::move(next);
    }
}

// ── Async node loading ────────────────────────────────────────────────────────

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
    if (static_cast<int>(loading_.size()) >= kMaxConcurrent) return;

    loading_.insert(nodeIdx);
    OocCloud*   cloud = cloud_;
    // Capture current density map only if density mode is active; leaf nodes
    // compute per-point densities in the same background thread as the load.
    DensityMap* dm = (colorMode_ == ColorMode::Density) ? densityMap_ : nullptr;

    using DataPtr = std::shared_ptr<std::vector<Point3f>>;
    auto* w = new QFutureWatcher<DataPtr>(this);

    // Quando il caricamento in background finisce, QFutureWatcher emette
    // "finished" sul thread UI (Qt garantisce che lo slot connesso giri sul
    // thread di this, cioè il thread principale): da qui si passa a
    // onNodeReady, che tocca cache_/ready_ solo dal thread giusto.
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
    w->setFuture(QtConcurrent::run([cloud, nodeIdx, dm]() -> DataPtr {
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
    loading_.erase(nodeIdx);
    if (!data || data->empty()) return;
    cache_[nodeIdx] = data;
    ready_.insert(nodeIdx);
    // Don't rebuild immediately: start/restart the batch timer so that all nodes
    // completing within the same 16ms window share a single rebuild + render.
    // Se il timer è già partito (altri nodi arrivati poco prima) non lo si
    // riavvia: scadrà comunque tra poco e raccoglierà anche questo nodo.
    if (!batchTimer_->isActive())
        batchTimer_->start();
}

// Scade batchTimer_ (16ms dopo il primo nodo arrivato in un batch): a questo
// punto si richiama updateScene(), che rivaluta la selezione e — trovando
// ora questi nodi in ready_ — li sostituirà ai placeholder-antenati usati
// fino a questo momento, poi si chiede a VTK di ridisegnare.
void LodManager::onBatchTimeout()
{
    updateScene();
    renderer_->GetRenderWindow()->Render();
}

// ── Color mode ───────────────────────────────────────────────────────────────
//
//   When switching to Density mode, leaf nodes already in cache must have their
//   per-point densities computed.  We do this in a single background task so the
//   main thread is never blocked.  When the task finishes, a forced rebuild picks
//   up the new per-point data.

// Cambia la modalità colore (RGB originale vs mappa di densità). Non
// ridisegna direttamente: azzera lastRendered_ per forzare updateScene() a
// considerare "cambiato" l'insieme visibile al prossimo giro e quindi a
// richiamare rebuildCloud() (che userà colorMode_ per scegliere i colori).
void LodManager::setColorMode(ColorMode m, DensityMap* dm)
{
    colorMode_  = m;
    densityMap_ = dm;
    lastRendered_.clear();

    if (m != ColorMode::Density || !dm) return;

    // Collect cached leaf nodes that don't have per-point data yet.
    using Job = std::pair<int, std::shared_ptr<std::vector<Point3f>>>;
    std::vector<Job> jobs;
    for (auto& [nodeIdx, data] : cache_) {
        if (cloud_->node(nodeIdx).childMask == 0 && !dm->pointDensities(nodeIdx))
            jobs.emplace_back(nodeIdx, data);   // shared_ptr keeps data alive
    }
    if (jobs.empty()) return;

    DensityMap* dmPtr = dm;
    OocCloud*   cloud = cloud_;   // outlives the background task (see openCloud)
    auto* w = new QFutureWatcher<void>(this);
    connect(w, &QFutureWatcher<void>::finished, this, [this, w]() {
        w->deleteLater();
        lastRendered_.clear();
        updateScene();
        renderer_->GetRenderWindow()->Render();
    });
    w->setFuture(QtConcurrent::run([jobs = std::move(jobs), dmPtr, cloud]() {
        for (auto& [nodeIdx, data] : jobs) {
            const NodeDesc& nd = cloud->node(nodeIdx);
            dmPtr->computeLeafPoints(nodeIdx, data->data(),
                                      static_cast<uint32_t>(data->size()),
                                      nd.bmin, nd.bmax);
        }
    }));
}

// ── Data access (for lasso highlight in MainWindow) ──────────────────────────

// Accesso di sola lettura ai punti già in cache di un nodo (usato da
// MainWindow per costruire l'evidenziazione del lazo): nullptr se il nodo
// non è (ancora) tra quelli caricati da questo LodManager.
const Point3f* LodManager::getNodeData(int nodeIdx, uint32_t& countOut) const
{
    auto it = cache_.find(nodeIdx);
    if (it == cache_.end()) { countOut = 0; return nullptr; }
    countOut = static_cast<uint32_t>(it->second->size());
    return it->second->data();
}
