#include "OocCloud.h"
#include <QDebug>
#include <QTemporaryDir>
#include <QFileInfo>
#include <algorithm>
#include <array>
#include <atomic>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <numeric>
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#else
#include <sys/mman.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#endif

#if defined(_OPENMP)
#include <omp.h>
#endif

// ── Destructor ───────────────────────────────────────────────────────────────

OocCloud::~OocCloud()
{
    unmapFile();
}

// ── Platform-specific memory-mapping helpers ─────────────────────────────────
// Wraps mmap (POSIX) / MapViewOfFile (Windows) behind a single mappedFile_
// pointer so the rest of the class (memcpy fast path, nodeDataView) stays
// platform-agnostic.

void OocCloud::unmapFile()
{
#ifdef _WIN32
    if (mappedFile_) {
        UnmapViewOfFile(mappedFile_);
        mappedFile_ = nullptr;
    }
    if (mapObject_) {
        CloseHandle(static_cast<HANDLE>(mapObject_));
        mapObject_ = nullptr;
    }
#else
    if (mappedFile_) {
        munmap(mappedFile_, mappedSize_);
        mappedFile_ = nullptr;
    }
#endif
    mappedSize_ = 0;
}

bool OocCloud::mapFile(const QString& path)
{
#ifdef _WIN32
    std::wstring wpath = path.toStdWString();
    HANDLE hFile = CreateFileW(wpath.c_str(), GENERIC_READ, FILE_SHARE_READ,
                                nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (hFile == INVALID_HANDLE_VALUE) return false;

    LARGE_INTEGER size;
    if (!GetFileSizeEx(hFile, &size) || size.QuadPart <= 0) {
        CloseHandle(hFile);
        return false;
    }

    HANDLE hMap = CreateFileMappingW(hFile, nullptr, PAGE_READONLY, 0, 0, nullptr);
    CloseHandle(hFile); // the mapping object keeps its own reference to the file
    if (!hMap) return false;

    void* m = MapViewOfFile(hMap, FILE_MAP_READ, 0, 0, 0);
    if (!m) {
        CloseHandle(hMap);
        return false;
    }

    mappedFile_ = m;
    mappedSize_ = static_cast<size_t>(size.QuadPart);
    mapObject_  = hMap;
    return true;
#else
    int fd = ::open(path.toStdString().c_str(), O_RDONLY);
    if (fd < 0) return false;

    struct stat sb;
    if (fstat(fd, &sb) != 0 || sb.st_size <= 0) {
        ::close(fd);
        return false;
    }

    size_t size = static_cast<size_t>(sb.st_size);
    void* m = mmap(nullptr, size, PROT_READ, MAP_SHARED, fd, 0);
    ::close(fd);
    if (m == MAP_FAILED) return false;

    mappedFile_ = m;
    mappedSize_ = size;
    madvise(mappedFile_, mappedSize_, MADV_RANDOM); // node data is accessed in random order (LOD traversal)
    return true;
#endif
}

// ── Helpers ──────────────────────────────────────────────────────────────────

// Distribution-INDEPENDENT upper bound on the number of octree nodes produced
// by buildNode() for `nPts` points starting at tree level `startLevel`.
//
// Two valid upper bounds are combined (their minimum is still an upper bound):
//
//  1. Consumption bound.  Every internal node permanently consumes exactly
//     INTERNAL_MAX distinct points as its subsample (internal nodes have
//     count > LEAF_MAX > INTERNAL_MAX, so the subsample always fills).  A point
//     belongs to exactly one node, hence  #internal ≤ nPts / INTERNAL_MAX.
//     Every node has ≤ 8 children, so  #total ≤ 8·#internal + 1.
//     ⇒  total ≤ 8·(nPts / INTERNAL_MAX) + 1.   Holds for ANY distribution.
//
//  2. Structural bound.  A full octree from startLevel..MAX_LEVEL:  Σ 8^k.
//     Tighter than (1) only for small nPts.
//
// NOTE: an earlier version summed 8^k until nPts/8^k ≤ LEAF_MAX. That is only
// correct for a *uniform* distribution — clustered data drives some nodes
// deeper than the uniform estimate and can exceed it, which corrupted the
// pre-allocated node block ("Node count exceeded estimate"). The consumption
// bound above is immune to clustering.
static uint64_t treeNodeBound(int64_t nPts, int startLevel)
{
    if (nPts <= 0) return 0;

    // (2) structural cap — perfect octree startLevel..MAX_LEVEL
    uint64_t geo = 0, levelNodes = 1;
    for (int lv = startLevel; lv <= MAX_LEVEL; ++lv) {
        geo += levelNodes;
        if (levelNodes > UINT64_MAX / 8) { geo = UINT64_MAX; break; }
        levelNodes *= 8;
    }

    // (1) consumption cap — 8·⌈nPts/INTERNAL_MAX⌉ + 1, with a small safety margin
    uint64_t cons = 8ull * (static_cast<uint64_t>(nPts) / INTERNAL_MAX + 1) + 8;

    return std::min(geo, cons);
}

static int allocNode(std::vector<NodeDesc>& nodes) {
    // nodes is the in-memory, index-addressable node table that mirrors what
    // will be serialized on disk. Indices are stable handles used throughout
    // recursion and in parent/child references.
    //
    // NodeDesc is plain-old-data: child pointers, bbox, level, offset, count.
    // Initializing every field explicitly here avoids undefined links in case
    // a node is created and populated in multiple subsequent steps.
    int idx = static_cast<int>(nodes.size());
    NodeDesc nd{};
    nd.selfIdx = idx;
    nd.childMask = 0;
    std::fill(std::begin(nd.childIdx), std::end(nd.childIdx), -1);
    nodes.push_back(nd);
    return idx;
}

// ── OocCloud::buildNode ──────────────────────────────────────────────────────
//   Recursive DFS octree builder.
//
//   Memory strategy (a node processing M points determines peak RAM):
//   1. The internal-node subsample is extracted by compacting pts IN PLACE
//      (survivors moved to the front, then pts.resize) — no second M-sized
//      "remaining" buffer is allocated.
//   2. The octant partition is a counting sort: pts (M) is scattered once into
//      a single "sorted" buffer (M). Transient peak here is 2× M.
//   3. pts is freed (swap-with-empty) right after the scatter, and "sorted" is
//      freed right after the child slices are cut — so neither survives into the
//      recursion. Without these explicit frees, clear() would keep the capacity
//      alive and drive the root-level peak to ~3× M.
//   4. Node point data is written to outFile_ immediately (writePoints), so the
//      payload never accumulates across nodes.

bool OocCloud::buildNode(std::vector<Point3f>& pts,
                          const float bmin[3], const float bmax[3],
                          int level, int selfIdx)
{
    // Each recursive invocation owns a spatial cell (bmin/bmax) and the points
    // currently assigned to that cell. The function materializes exactly one
    // octree node and then optionally recurses into children.
    //
    // Important invariants:
    // - pts contains only points in this node's bbox.
    // - selfIdx already exists in nodes_ and is the destination descriptor.
    // - node point payload is written to disk immediately, not retained.
    //
    // Come funziona in breve: la funzione riceve TUTTI i punti già assegnati
    // a una cella di spazio (bmin/bmax) e decide se questa cella è una foglia
    // (scrive tutti i punti e basta) oppure un nodo interno (tiene un
    // sottocampione, smista il resto negli 8 sotto-ottanti e richiama se
    // stessa ricorsivamente su ciascuno, level+1). "pts" viene consumato:
    // alla fine della funzione è vuoto, indipendentemente dal ramo preso.
    std::memcpy(nodes_[selfIdx].bmin, bmin, 12);
    std::memcpy(nodes_[selfIdx].bmax, bmax, 12);
    nodes_[selfIdx].level = level;

    const int64_t count = static_cast<int64_t>(pts.size());
    // Foglia se i punti stanno sotto la soglia LEAF_MAX oppure se si è già
    // arrivati alla profondità massima MAX_LEVEL (cap di sicurezza, evita
    // ricorsione infinita nel caso patologico di punti quasi coincidenti che
    // non si separerebbero mai per bisezione dello spazio).
    bool isLeaf = (count <= LEAF_MAX || level >= MAX_LEVEL);

    auto writePoints = [&](std::vector<Point3f>& data) -> bool {
        // writePoints is the key RAM-saving primitive:
        // 1) reserve a contiguous byte range in the output stream,
        // 2) write raw Point3f bytes once,
        // 3) store offset/count in NodeDesc,
        // 4) free the vector payload promptly.
        //
        // The mutex is required because sibling subtrees may call buildNode in
        // parallel (OpenMP), but they all share one output stream and one write
        // cursor (buildWriteOffset_).
        // In pratica: questa lambda è l'UNICO punto in cui i punti di un nodo
        // toccano il file .ooc. Viene chiamata sia per le foglie (con tutti i
        // punti) sia per i nodi interni (con solo il sottocampione), quindi
        // il formato su disco non distingue i due casi: dataOffset/pointCount
        // bastano per rileggerli allo stesso modo in loadNodeData().
        const auto bytes = static_cast<std::streamsize>(data.size() * sizeof(Point3f));
        {
            std::lock_guard<std::mutex> ioLock(buildIoMutex_);
            nodes_[selfIdx].dataOffset  = buildWriteOffset_;
            nodes_[selfIdx].pointCount  = static_cast<uint32_t>(data.size());
            outFile_->write(reinterpret_cast<const char*>(data.data()), bytes);
            if (!outFile_->good()) return false;
            buildWriteOffset_ += static_cast<uint64_t>(bytes);
        }
        data.clear();   // libera subito la RAM del payload appena scritto su disco
        return true;
    };

    if (isLeaf) {
        // Leaf policy: store every point assigned to this cell as-is.
        // No further subdivision is done either because the node is small
        // enough (count <= LEAF_MAX) or max depth has been reached.
        // Caso semplice: nessuno smistamento, nessuna ricorsione, si scrive
        // "pts" così com'è e si esce.
        return writePoints(pts);
    }

    // ── Extract subsample (every stride-th point), compacting in place ───────
    // Nodo interno: NON tiene tutti i punti, solo un sottocampione fino a
    // INTERNAL_MAX (es. per il LOD "da lontano" — vedi LodManager). "stride"
    // è il passo di campionamento: se count=800.000 e INTERNAL_MAX=8000,
    // stride=100 → si prende 1 punto ogni 100, distribuiti uniformemente
    // nell'array (non i primi 8000, che potrebbero essere spazialmente
    // raggruppati per come sono arrivati dal formato sorgente).
    int stride = std::max(1, static_cast<int>(count / INTERNAL_MAX));

    std::vector<Point3f> myPts;
    myPts.reserve(INTERNAL_MAX);

    // Ottimizzazione RAM: invece di allocare un secondo vettore "remaining"
    // grande quanto pts per i punti non campionati (picco 2× pts, che alla
    // radice sono gigabyte), si COMPATTA pts in place. I punti campionati
    // vanno in myPts; i sopravvissuti vengono spostati in testa a pts stesso
    // (writePos <= i sempre, quindi non si sovrascrive mai un punto non ancora
    // letto). Point3f è POD (trivially copyable): l'assegnazione basta, niente
    // move espliciti. Alla fine pts contiene i soli sopravvissuti in [0,writePos).
    int64_t writePos = 0;
    for (int64_t i = 0; i < count; ++i) {
        if (i % stride == 0 && static_cast<int>(myPts.size()) < INTERNAL_MAX)
            myPts.push_back(pts[static_cast<size_t>(i)]);
        else
            pts[static_cast<size_t>(writePos++)] = pts[static_cast<size_t>(i)];
    }
    pts.resize(static_cast<size_t>(writePos));
    // pts è ora il nostro unico buffer di lavoro con i punti da ripartire.
    // La sua capacity resta pari a count finché non viene liberato dopo lo
    // scatter in "sorted" più sotto — nessun secondo array grande quanto pts.

    // Write this internal node's representative subsample now; the remainder
    // is what gets spatially repartitioned among children.
    // Il campione del nodo va su disco SUBITO (non aspetta che i figli siano
    // pronti): questo è ciò che permette a loadNodeData() di mostrare questo
    // livello dell'octree indipendentemente da quanto dei figli è caricato.
    if (!writePoints(myPts)) return false;

    // ── Partition surviving points by octant using counting sort (O(N)) ──────
    // Stessa identica idea di binning geometrico vista in buildStreaming
    // (centro della cella corrente -> 3 confronti -> chiave a 3 bit 0..7),
    // qui applicata ricorsivamente ad ogni livello dell'octree: cx/cy/cz sono
    // il centro di QUESTA cella (bmin/bmax), non della bbox globale.
    float cx = (bmin[0] + bmax[0]) * 0.5f;
    float cy = (bmin[1] + bmax[1]) * 0.5f;
    float cz = (bmin[2] + bmax[2]) * 0.5f;

    auto octKey = [cx, cy, cz](const Point3f& p) -> int {
        return ((p.x >= cx) ? 1 : 0)
             | ((p.y >= cy) ? 2 : 0)
             | ((p.z >= cz) ? 4 : 0);
    };

    const int64_t remCount = writePos;   // punti sopravvissuti da ripartire

    // Invece di 8 vector separati (un push_back loop per ottante, con 8
    // riallocazioni indipendenti), si usa un counting sort: prima si contano
    // quanti punti cadono in ciascun ottante (counts[0..7])...
    // Count points per octant. Parallel path keeps per-thread histograms and
    // merges them deterministically.
    // All point counts / offsets / split indices are int64_t: a node can hold
    // billions of points, and the work-split term (n * tid) would overflow a
    // 32-bit int once n × threadCount exceeds 2^31 (e.g. 67M pts × 32 threads).
    int64_t counts[8] = {};
#if defined(_OPENMP)
    const bool useParallelPartition = (!omp_in_parallel() && remCount >= 100000);
    int threadCount = 1;
    std::vector<std::array<int64_t, 8>> localCounts;
    if (remCount > 0 && useParallelPartition) {
        const int maxThreads = std::max(1, omp_get_max_threads());
        localCounts.assign(static_cast<size_t>(maxThreads), std::array<int64_t, 8>{});

#pragma omp parallel
        {
            const int tid = omp_get_thread_num();

#pragma omp single
            threadCount = omp_get_num_threads();

            auto& local = localCounts[static_cast<size_t>(tid)];
            local.fill(0);

            const int64_t n     = remCount;
            const int64_t start = (n * tid) / threadCount;
            const int64_t end   = (n * (tid + 1)) / threadCount;
            for (int64_t idx = start; idx < end; ++idx)
                ++local[octKey(pts[static_cast<size_t>(idx)])];
        }

        for (int t = 0; t < threadCount; ++t)
            for (int i = 0; i < 8; ++i)
                counts[i] += localCounts[static_cast<size_t>(t)][i];
    } else {
        for (const auto& p : pts) ++counts[octKey(p)];
    }
#else
    for (const auto& p : pts) ++counts[octKey(p)];
#endif

    // Prefix-sum → starting offsets.
    // offsets[i] is the first index in sorted[] dedicated to octant i.
    // Together, counts[] and offsets[] are the metadata for counting sort.
    // ...poi, sommando i conteggi in ordine (prefix-sum), si sa già ESATTAMENTE
    // dove inizia il blocco di ogni ottante nell'array finale "sorted" — senza
    // bisogno di riallocare mentre si smista. Es. counts=[3,5,0,2,...] dà
    // offsets=[0,3,8,8,10,...]: l'ottante 2 (vuoto) e l'ottante 3 iniziano
    // allo stesso indice 8.
    int64_t offsets[8]; offsets[0] = 0;
    for (int i = 1; i < 8; ++i) offsets[i] = offsets[i-1] + counts[i-1];

    // Scatter into sorted array
    // Una singola allocazione della dimensione esatta (remCount), poi ogni
    // punto viene scritto direttamente nella sua posizione finale
    // (pos[octKey(p)]++, che avanza dentro il blocco del suo ottante): alla
    // fine "sorted" contiene tutti i punti raggruppati per ottante, pronti
    // per essere tagliati a fette con offsets[i]/counts[i] più sotto.
    std::vector<Point3f> sorted(static_cast<size_t>(remCount));
#if defined(_OPENMP)
    if (remCount > 0) {
        if (useParallelPartition && threadCount > 1) {
            // threadOffsets[t][oct] gives thread t a private contiguous write
            // interval inside octant oct. This removes the need for atomics.
            std::vector<std::array<int64_t, 8>> threadOffsets(static_cast<size_t>(threadCount), std::array<int64_t, 8>{});
            for (int oct = 0; oct < 8; ++oct) {
                int64_t acc = offsets[oct];
                for (int t = 0; t < threadCount; ++t) {
                    threadOffsets[static_cast<size_t>(t)][oct] = acc;
                    acc += localCounts[static_cast<size_t>(t)][oct];
                }
            }

#pragma omp parallel num_threads(threadCount)
            {
                const int tid = omp_get_thread_num();
                auto pos = threadOffsets[static_cast<size_t>(tid)];
                const int64_t n     = remCount;
                const int64_t start = (n * tid) / threadCount;
                const int64_t end   = (n * (tid + 1)) / threadCount;
                for (int64_t idx = start; idx < end; ++idx) {
                    auto& p = pts[static_cast<size_t>(idx)];
                    const int key = octKey(p);
                    // Point order inside one octant is not semantically
                    // relevant, only the partition boundaries are.
                    sorted[static_cast<size_t>(pos[key]++)] = std::move(p);
                }
            }
        } else {
            int64_t pos[8]; std::copy(offsets, offsets + 8, pos);
            for (auto& p : pts) sorted[static_cast<size_t>(pos[octKey(p)]++)] = std::move(p);
        }
    }
#else
    {
        int64_t pos[8]; std::copy(offsets, offsets + 8, pos);
        for (auto& p : pts) sorted[static_cast<size_t>(pos[octKey(p)]++)] = std::move(p);
    }
#endif
    // pts svuotato in "sorted": libera subito la sua capacity (era grande
    // quanto il conteggio del nodo) invece di trascinarla per tutta la fase
    // figli + ricorsione. Swap con un vettore vuoto è l'unico modo per
    // restituire davvero la memoria (clear() manterrebbe la capacity).
    { std::vector<Point3f> dead; dead.swap(pts); }

    // ── Recurse into non-empty octants ───────────────────────────────────────
    // Struttura di appoggio: raccoglie tutto il necessario per la chiamata
    // ricorsiva di un figlio (indice nodo già allocato, sua bbox, suoi punti)
    // PRIMA di richiamare buildNode, in modo che il ramo parallelo sotto possa
    // lanciare le ricorsioni senza dover rifare questa preparazione.
    struct ChildWork {
        int idx = -1;
        std::array<float, 3> bmin{};
        std::array<float, 3> bmax{};
        std::vector<Point3f> pts;
    };

    std::vector<ChildWork> children;
    children.reserve(8);

    for (int i = 0; i < 8; ++i) {
        if (counts[i] == 0) continue;   // ottante vuoto: nessun figlio da creare

        ChildWork child;
        // Bbox del figlio i: stessa bisezione a metà vista ovunque, applicata
        // qui alla cella corrente (bmin/bmax, centro cx/cy/cz).
        child.bmin[0] = (i & 1) ? cx : bmin[0];  child.bmax[0] = (i & 1) ? bmax[0] : cx;
        child.bmin[1] = (i & 2) ? cy : bmin[1];  child.bmax[1] = (i & 2) ? bmax[1] : cy;
        child.bmin[2] = (i & 4) ? cz : bmin[2];  child.bmax[2] = (i & 4) ? bmax[2] : cz;

        // I punti del figlio i sono esattamente la fetta [offsets[i], offsets[i]+counts[i])
        // di "sorted" preparata dal counting sort sopra: si spostano (move
        // iterator, niente copie) in un vettore indipendente per il figlio.
        child.pts = std::vector<Point3f>(
            std::make_move_iterator(sorted.begin() + offsets[i]),
            std::make_move_iterator(sorted.begin() + offsets[i] + counts[i]));

        // Child index is allocated before recursion so the parent can store a
        // complete child table (childIdx + childMask) immediately.
        // Si alloca subito l'indice del nodo figlio (childIdx/childMask) così
        // che, anche se la ricorsione qui sotto girasse in parallelo su più
        // thread, il nodo padre "selfIdx" abbia già la sua tabella dei figli
        // completa e coerente prima ancora che i figli vengano popolati.
        {
            std::lock_guard<std::mutex> nodesLock(buildNodesMutex_);
            child.idx = allocNode(nodes_);
        }
        nodes_[selfIdx].childIdx[i] = child.idx;
        nodes_[selfIdx].childMask  |= static_cast<uint8_t>(1 << i);

        children.push_back(std::move(child));
    }

    // I punti sono ora tutti nelle slice dei figli (children[*].pts): "sorted"
    // non serve più. Liberarne subito la capacity (grande quanto il nodo) evita
    // che resti allocata in parallelo alla ricorsione sottostante, che a sua
    // volta rialloca i propri buffer — senza questo swap il picco al livello
    // radice sarebbe sorted(N) + children(N) durante tutta la ricorsione.
    { std::vector<Point3f> dead; dead.swap(sorted); }

#if defined(_OPENMP)
    // Si parallelizza SOLO al primo livello di split (level==0) e solo se
    // non si è già dentro una regione parallela (buildStreaming può già aver
    // lanciato più settori in parallelo, vedi altrove): evita di annidare
    // thread dentro thread, che peggiorerebbe le prestazioni.
    const bool runParallelChildren = (level == 0 && children.size() > 1 && !omp_in_parallel());
    if (runParallelChildren) {
    // Coarse parallelism at the first split level gives enough work per
    // task to amortize scheduling/locking overhead.
        std::atomic<bool> ok{true};
#pragma omp parallel for schedule(dynamic)
        for (int c = 0; c < static_cast<int>(children.size()); ++c) {
            if (!ok.load(std::memory_order_relaxed)) continue;
            auto& child = children[static_cast<size_t>(c)];
            // Ogni thread ricorre indipendentemente su UN figlio: da qui in
            // poi ogni sotto-albero è autonomo (propri punti, propria bbox),
            // quindi non serve altra sincronizzazione oltre ai mutex già
            // presenti in writePoints()/allocNode().
            if (!buildNode(child.pts, child.bmin.data(), child.bmax.data(), level + 1, child.idx))
                ok.store(false, std::memory_order_relaxed);
        }
        return ok.load(std::memory_order_relaxed);
    }
#endif

    // Caso sequenziale (o livelli più profondi): ricorsione DFS classica,
    // un figlio alla volta, stesso identico corpo della funzione.
    for (auto& child : children)
        if (!buildNode(child.pts, child.bmin.data(), child.bmax.data(), level + 1, child.idx))
            return false;

    return true;
}

// ── OocCloud::build ──────────────────────────────────────────────────────────
//
//   File layout:
//     [OocHeader]
//     [nodeCount × NodeDesc]        ← written TWICE: placeholder then real
//     [64-byte alignment padding]
//     [point data — written node by node during recursion]
//
//   Using a two-seek approach: write placeholder header+nodes, fill in point
//   data during recursion, then seek back and overwrite with real metadata.
//   This keeps the file layout simple and avoids pre-computing node count.

bool OocCloud::build(const QString& outPath, std::vector<Point3f> pts)
{
    if (pts.empty()) { qWarning() << "OocCloud::build: empty point set"; return false; }

    // ── Compute global AABB ──────────────────────────────────────────────────
    float bmin[3] = {pts[0].x, pts[0].y, pts[0].z};
    float bmax[3] = {pts[0].x, pts[0].y, pts[0].z};

#if defined(_OPENMP)
    if (pts.size() >= 200000) {
        // Parallel reduction over point chunks:
        // each thread computes a local AABB, then locals are merged.
        const int maxThreads = std::max(1, omp_get_max_threads());
        std::vector<std::array<float, 3>> tMin(static_cast<size_t>(maxThreads), {
            std::numeric_limits<float>::infinity(),
            std::numeric_limits<float>::infinity(),
            std::numeric_limits<float>::infinity()
        });
        std::vector<std::array<float, 3>> tMax(static_cast<size_t>(maxThreads), {
            -std::numeric_limits<float>::infinity(),
            -std::numeric_limits<float>::infinity(),
            -std::numeric_limits<float>::infinity()
        });

#pragma omp parallel
        {
            const int tid = omp_get_thread_num();
            const int nth = omp_get_num_threads();
            const int64_t n     = static_cast<int64_t>(pts.size());
            const int64_t start = (n * tid) / nth;
            const int64_t end   = (n * (tid + 1)) / nth;

            auto& lmin = tMin[static_cast<size_t>(tid)];
            auto& lmax = tMax[static_cast<size_t>(tid)];

            for (int64_t i = start; i < end; ++i) {
                const auto& p = pts[static_cast<size_t>(i)];
                lmin[0] = std::min(lmin[0], p.x); lmax[0] = std::max(lmax[0], p.x);
                lmin[1] = std::min(lmin[1], p.y); lmax[1] = std::max(lmax[1], p.y);
                lmin[2] = std::min(lmin[2], p.z); lmax[2] = std::max(lmax[2], p.z);
            }
        }

        for (int t = 0; t < maxThreads; ++t) {
            const auto& lmin = tMin[static_cast<size_t>(t)];
            const auto& lmax = tMax[static_cast<size_t>(t)];
            bmin[0] = std::min(bmin[0], lmin[0]); bmax[0] = std::max(bmax[0], lmax[0]);
            bmin[1] = std::min(bmin[1], lmin[1]); bmax[1] = std::max(bmax[1], lmax[1]);
            bmin[2] = std::min(bmin[2], lmin[2]); bmax[2] = std::max(bmax[2], lmax[2]);
        }
    } else {
        for (const auto& p : pts) {
            bmin[0] = std::min(bmin[0], p.x); bmax[0] = std::max(bmax[0], p.x);
            bmin[1] = std::min(bmin[1], p.y); bmax[1] = std::max(bmax[1], p.y);
            bmin[2] = std::min(bmin[2], p.z); bmax[2] = std::max(bmax[2], p.z);
        }
    }
#else
    for (const auto& p : pts) {
        bmin[0] = std::min(bmin[0], p.x); bmax[0] = std::max(bmax[0], p.x);
        bmin[1] = std::min(bmin[1], p.y); bmax[1] = std::max(bmax[1], p.y);
        bmin[2] = std::min(bmin[2], p.z); bmax[2] = std::max(bmax[2], p.z);
    }
#endif
    for (int k = 0; k < 3; ++k) { bmin[k] -= 0.001f; bmax[k] += 0.001f; }

    hdr_.magic       = OOC_MAGIC;
    hdr_.version     = OOC_VERSION;
    hdr_.totalPoints = pts.size();
    std::memcpy(hdr_.globalBmin, bmin, 12);
    std::memcpy(hdr_.globalBmax, bmax, 12);

    qInfo() << "Building octree for" << pts.size() << "points...";

    // ── Pre-allocate output file with placeholder header + node block ────────
    // Reserve space for an upper-bound number of nodes so we can seek back
    // and write real NodeDescs after recursion fills them in.
    const uint64_t totalPts = pts.size();
    // treeNodeBound() is now a distribution-independent upper bound (≥ the real
    // node count for ANY input), so a single value drives the file pre-allocation,
    // the nodes_ reservation (no mid-build reallocation under OpenMP), and the
    // end-of-build safety check.
    uint64_t maxNodes = std::max(treeNodeBound(static_cast<int64_t>(totalPts), 0),
                                 uint64_t{1024});

    uint64_t dataBase = sizeof(OocHeader) + maxNodes * sizeof(NodeDesc);
    dataBase = (dataBase + 63) & ~uint64_t{63};

    // 64-byte alignment keeps point payload naturally aligned after the node
    // table and generally improves mmap/cache friendliness.

    std::ofstream f(outPath.toStdString(), std::ios::binary | std::ios::trunc);
    if (!f) { qWarning() << "Cannot write" << outPath; return false; }

    // Write zeroed placeholder header + node block
    {
        OocHeader zeroHdr{};
        f.write(reinterpret_cast<const char*>(&zeroHdr), sizeof(zeroHdr));
        NodeDesc zeroNode{};
        for (uint64_t i = 0; i < maxNodes; ++i)
            f.write(reinterpret_cast<const char*>(&zeroNode), sizeof(zeroNode));
        // Alignment padding
        uint64_t pos = sizeof(OocHeader) + maxNodes * sizeof(NodeDesc);
        while (pos < dataBase) { f.put('\0'); ++pos; }
    }

    // ── Build octree, writing node data directly to f ────────────────────────
    nodes_.clear();
    nodes_.reserve(static_cast<size_t>(maxNodes));
    outFile_          = &f;
    buildWriteOffset_ = dataBase;

    allocNode(nodes_);
    // Root call owns the full point set and recursively emits the complete
    // octree payload to disk.
    bool ok = buildNode(pts, bmin, bmax, 0, 0);

    outFile_          = nullptr;

    if (!ok) { qWarning() << "buildNode failed (I/O error?)"; return false; }

    const uint64_t realNodeCount = nodes_.size();
    if (realNodeCount > maxNodes) {
        qWarning() << "Node count exceeded estimate:" << realNodeCount << ">" << maxNodes;
        return false;
    }

    qInfo() << "  Nodes:" << realNodeCount
            << "  Written:" << buildWriteOffset_ / (1024*1024) << "MB";

    // ── Seek back and write real header + node array ─────────────────────────
    hdr_.nodeCount = static_cast<uint32_t>(realNodeCount);
    f.seekp(0);
    f.write(reinterpret_cast<const char*>(&hdr_), sizeof(hdr_));
    for (const auto& nd : nodes_)
        f.write(reinterpret_cast<const char*>(&nd), sizeof(nd));

    if (!f.good()) { qWarning() << "Write error finalising" << outPath; return false; }

    path_ = outPath;
    return true;
}

// ── OocCloud::buildStreaming ─────────────────────────────────────────────────
//
//   For files whose point data does not fit in RAM.
//
//   Algorithm (single file read):
//   1. Stream all points through readerFn, binning them into 8 temporary
//      sector files (one per top-level octant of the world-space bbox).
//      Each bin is buffered to keep I/O large.
//   2. Load each sector file sequentially into RAM, build its sub-octree via
//      the existing buildNode(), and collect a subsample for the root node.
//   3. Write the root node sample, then seek back to finalise the header.
//
//   Peak RAM ≈ largest_sector_size × 16 bytes.
//   For a 30 GB cloud on 8 GB RAM: each of the 8 sectors is ~3.75 GB.
//   If that is still too large, increase SPLIT_DEPTH to 2 (64 sectors, ~470 MB
//   each for 30 GB), which needs at most ~470 MB of working RAM per sector.

bool OocCloud::buildStreaming(const QString& outPath,
                              const float rawBmin[3], const float rawBmax[3],
                              std::function<bool(BatchCb, QString*)> readerFn,
                              QString* error)
{
    // Streaming build avoids storing the full cloud in RAM:
    // - pass 1 bins streamed batches into temporary sector files,
    // - pass 2 processes each sector independently via buildNode.

    // ── Bbox with safety margin ──────────────────────────────────────────────
    // bmin/bmax arrivano da CloudReader::peekBbox (letti dall'header del file,
    // senza aprire i punti): il margine di 0.001 evita che un punto esattamente
    // sul bordo della bbox finisca fuori per un errore di arrotondamento float.
    float bmin[3] = { rawBmin[0]-0.001f, rawBmin[1]-0.001f, rawBmin[2]-0.001f };
    float bmax[3] = { rawBmax[0]+0.001f, rawBmax[1]+0.001f, rawBmax[2]+0.001f };
    // Centro geometrico della bbox: è il piano di taglio che divide lo spazio
    // nei primi 8 ottanti (livello 0 dell'octree, oct0).
    const float cx0 = (bmin[0]+bmax[0])*0.5f;
    const float cy0 = (bmin[1]+bmax[1])*0.5f;
    const float cz0 = (bmin[2]+bmax[2])*0.5f;

    // 2-level split → 64 sectors.
    // For a 1.28 B-point cloud: each sector ≈ 20 M pts = 320 MB.
    // Peak RAM per sector ≈ 2× sector size (pts + sorted transient in buildNode) ≈ 640 MB.
    // This is ~8× less than the original 8-sector approach (2.56 GB per sector).
    // In pratica: invece di dividere lo spazio una volta sola in 8 parti (8^1),
    // lo si divide due volte (8^2 = 64): ogni ottante di livello 0 viene a sua
    // volta tagliato in 8 sotto-ottanti. Più sono i settori, più piccolo (e
    // quindi più economico in RAM) è ciascun pezzo da costruire nel pass 2.
    constexpr int SPLIT_DEPTH = 2;    // buildNode partirà da questo livello dell'octree
    constexpr int SECT_COUNT  = 64;   // 8^2 settori totali
    constexpr int WRITE_BUF   = 8192; // punti accumulati in RAM prima di scrivere su disco

    // ── Precompute level-1 sub-centers for each of the 8 level-0 octants ────
    // Used to bin each point to the correct level-1 sub-octant (oct1) given
    // that it already belongs to a level-0 octant (oct0).
    // Per ognuno degli 8 ottanti di livello 0 si calcola qui il SUO centro
    // (cx1/cy1/cz1), cioè il piano di taglio che lo suddivide ulteriormente
    // negli 8 sotto-ottanti di livello 1. Calcolarli una volta sola fuori dal
    // ciclo sui punti evita di rifare questa geometria per ogni punto letto.
    float cx1[8], cy1[8], cz1[8];
    for (int oct0 = 0; oct0 < 8; ++oct0) {
        float xlo = (oct0&1) ? cx0 : bmin[0],  xhi = (oct0&1) ? bmax[0] : cx0;
        float ylo = (oct0&2) ? cy0 : bmin[1],  yhi = (oct0&2) ? bmax[1] : cy0;
        float zlo = (oct0&4) ? cz0 : bmin[2],  zhi = (oct0&4) ? bmax[2] : cz0;
        cx1[oct0] = (xlo+xhi)*0.5f;
        cy1[oct0] = (ylo+yhi)*0.5f;
        cz1[oct0] = (zlo+zhi)*0.5f;
    }

    // ── Temp directory on the same filesystem as outPath ────────────────────
    // Cartella temporanea accanto al .ooc finale (stesso filesystem, per
    // evitare copie cross-device quando più avanti si leggono/scrivono i
    // settori). Viene ripulita automaticamente alla distruzione di tmpDir.
    QString tmpTemplate = QFileInfo(outPath).absolutePath() + "/.ooc_tmp_XXXXXX";
    QTemporaryDir tmpDir(tmpTemplate);
    if (!tmpDir.isValid()) {
        if (error) *error = "Cannot create temp directory next to " + outPath;
        return false;
    }

    // ── Open 64 sector temp files ────────────────────────────────────────────
    // Un file temporaneo per settore (sect.bin, sect in 0..63): qui i punti
    // verranno smistati per zona geografica durante il pass 1, prima ancora
    // di sapere quanti punti finiranno in ciascun settore.
    std::vector<std::ofstream> sectFiles(SECT_COUNT);
    for (int i = 0; i < SECT_COUNT; ++i) {
        sectFiles[i].open(
            (tmpDir.path() + QString("/%1.bin").arg(i)).toStdString(),
            std::ios::binary | std::ios::trunc);
        if (!sectFiles[i]) {
            if (error) *error = "Cannot create sector temp file";
            return false;
        }
    }

    // Un piccolo buffer in RAM per settore (max WRITE_BUF punti = 128 KB):
    // i punti si accumulano qui e vengono scritti su disco a blocchi, invece
    // che con una write() per ogni singolo punto (I/O molto più efficiente).
    std::vector<std::vector<Point3f>> sectBufs(SECT_COUNT);
    for (auto& b : sectBufs) b.reserve(WRITE_BUF);

    // Svuota il buffer del settore s scrivendolo in coda al suo file temp.
    auto flushSector = [&](int s) {
        auto& b = sectBufs[s];
        if (!b.empty()) {
            sectFiles[s].write(
                reinterpret_cast<const char*>(b.data()),
                static_cast<std::streamsize>(b.size() * sizeof(Point3f)));
            b.clear();
        }
    };

    // ── Pass 1: stream file, bin each point to one of 64 sector files ────────
    // sectCounts[i] tracks points landed in sector i; used after pass 1 to
    // derive a tight per-sector node-count bound without re-reading files.
    // Qui avviene lo "streaming" vero e proprio: readerFn (definito in
    // main.cpp, importWithProgress) invoca CloudReader::read, che a sua volta
    // legge il file sorgente a blocchi (es. 65536 punti alla volta per il LAS,
    // vedi CloudReader.cpp) e chiama QUESTA lambda una volta per blocco.
    // Non si aspetta mai di avere tutto il file in memoria: ogni batch che
    // arriva viene smistato subito nei buffer di settore e poi scartato.
    int64_t totalN = 0;
    std::vector<int64_t> sectCounts(SECT_COUNT, 0);
    bool readOk = readerFn(
        [&](std::vector<Point3f>&& batch, int64_t /*total*/) {
#if defined(_OPENMP)
            if (batch.empty()) return;

            // Sopra i 200k punti conviene smistare il batch in parallelo con
            // OpenMP (sotto); per batch piccoli l'overhead dei thread non
            // varrebbe la pena, quindi si fa il ciclo semplice qui sotto.
            const bool useParallelBatch = (!omp_in_parallel() && batch.size() >= 200000);
            if (!useParallelBatch) {
                for (auto& p : batch) {
                    // Two-level octant coding:
                    // oct0 = top-level octant in global bbox,
                    // oct1 = sub-octant inside that oct0 cell,
                    // sect = unique sector id in [0,63].
                    // Per ogni punto: 3 confronti (x,y,z vs il centro cx0/cy0/cz0)
                    // producono un numero a 3 bit (0..7) che identifica l'ottante
                    // di livello 0; poi altri 3 confronti contro il centro DEL
                    // SUO ottante (cx1[oct0] ecc., precalcolati sopra) danno il
                    // sotto-ottante di livello 1. Combinando i due si ottiene
                    // l'indice di settore univoco 0..63: è la stessa identica
                    // suddivisione spaziale che l'octree userà per i nodi.
                    int oct0 = ((p.x >= cx0)?1:0) | ((p.y >= cy0)?2:0) | ((p.z >= cz0)?4:0);
                    int oct1 = ((p.x >= cx1[oct0])?1:0)
                             | ((p.y >= cy1[oct0])?2:0)
                             | ((p.z >= cz1[oct0])?4:0);
                    int sect = oct0 * 8 + oct1;
                    // Il punto va nel buffer del SUO settore (non in un buffer
                    // condiviso): buffer pieno -> flush su disco -> libera RAM.
                    sectBufs[sect].push_back(p);
                    if (static_cast<int>(sectBufs[sect].size()) >= WRITE_BUF)
                        flushSector(sect);
                    ++sectCounts[sect];
                    ++totalN;
                }
                return;
            }

            // Versione parallela dello stesso identico binning: il batch viene
            // diviso in fette contigue, una per thread (start/end), ognuno
            // classifica i "suoi" punti in bin LOCALI (tlsBufs/tlsCounts) per
            // evitare che più thread scrivano nello stesso sectBufs[sect]
            // contemporaneamente (nessun lock necessario durante il calcolo).
            const int64_t n = static_cast<int64_t>(batch.size());
            const int threadCount = std::max(1, omp_get_max_threads());
            std::vector<std::array<std::vector<Point3f>, SECT_COUNT>> tlsBufs(
                static_cast<size_t>(threadCount));
            std::vector<std::array<int64_t, SECT_COUNT>> tlsCounts(
                static_cast<size_t>(threadCount), std::array<int64_t, SECT_COUNT>{});

#pragma omp parallel num_threads(threadCount)
            {
                const int tid = omp_get_thread_num();
                const int64_t start = (n * tid) / threadCount;
                const int64_t end   = (n * (tid + 1)) / threadCount;

                auto& localBufs = tlsBufs[static_cast<size_t>(tid)];
                auto& localCnts = tlsCounts[static_cast<size_t>(tid)];
                localCnts.fill(0);

                // Stessa logica di classificazione oct0/oct1/sect di sopra,
                // ma scritta nei bin privati di questo thread.
                for (int64_t idx = start; idx < end; ++idx) {
                    const auto& p = batch[static_cast<size_t>(idx)];
                    int oct0 = ((p.x >= cx0)?1:0) | ((p.y >= cy0)?2:0) | ((p.z >= cz0)?4:0);
                    int oct1 = ((p.x >= cx1[oct0])?1:0)
                             | ((p.y >= cy1[oct0])?2:0)
                             | ((p.z >= cz1[oct0])?4:0);
                    int sect = oct0 * 8 + oct1;
                    // Thread-local bins prevent contention during heavy ingest.
                    localBufs[sect].push_back(p);
                    ++localCnts[sect];
                }
            }

            // Dopo la regione parallela (tutti i thread hanno finito): si
            // riportano i bin locali di ciascun thread nei buffer di settore
            // condivisi, un settore alla volta, con lo stesso flush-su-soglia
            // usato nel ramo sequenziale sopra.
            for (int t = 0; t < threadCount; ++t) {
                for (int sect = 0; sect < SECT_COUNT; ++sect) {
                    auto& src = tlsBufs[static_cast<size_t>(t)][sect];
                    if (!src.empty()) {
                        auto& dst = sectBufs[sect];
                        dst.insert(dst.end(),
                                   std::make_move_iterator(src.begin()),
                                   std::make_move_iterator(src.end()));
                        if (static_cast<int>(dst.size()) >= WRITE_BUF)
                            flushSector(sect);
                    }
                    const int64_t c = tlsCounts[static_cast<size_t>(t)][sect];
                    sectCounts[sect] += c;
                    totalN += c;
                }
            }
#else
            for (auto& p : batch) {
                int oct0 = ((p.x >= cx0)?1:0) | ((p.y >= cy0)?2:0) | ((p.z >= cz0)?4:0);
                int oct1 = ((p.x >= cx1[oct0])?1:0)
                         | ((p.y >= cy1[oct0])?2:0)
                         | ((p.z >= cz1[oct0])?4:0);
                int sect = oct0 * 8 + oct1;
                sectBufs[sect].push_back(p);
                if (static_cast<int>(sectBufs[sect].size()) >= WRITE_BUF)
                    flushSector(sect);
                ++sectCounts[sect];
                ++totalN;
            }
#endif
        },
        error);

    if (!readOk) return false;

    // Fine del pass 1: si svuotano gli ultimi buffer parziali rimasti in RAM
    // (quelli che non avevano ancora raggiunto WRITE_BUF) e si chiudono i 64
    // file temporanei. A questo punto TUTTI i punti del file sorgente sono
    // già su disco, smistati per settore geografico, e la RAM occupata dai
    // buffer viene rilasciata: si può passare al pass 2 senza avere più
    // l'intera nuvola (né una sua frazione consistente) in memoria.
    for (int i = 0; i < SECT_COUNT; ++i) { flushSector(i); sectFiles[i].close(); }
    sectBufs.clear();
    sectBufs.shrink_to_fit();

    qInfo() << "buildStreaming: binned" << totalN << "pts into" << SECT_COUNT << "sectors";

    // ── Setup output file (placeholder header + node block) ──────────────────
    hdr_.magic       = OOC_MAGIC;
    hdr_.version     = OOC_VERSION;
    hdr_.totalPoints = static_cast<uint64_t>(totalN);
    std::memcpy(hdr_.globalBmin, bmin, 12);
    std::memcpy(hdr_.globalBmax, bmax, 12);

    // Compute maxNodes from actual per-sector point counts using treeNodeBound(),
    // which is a distribution-independent upper bound (≥ real node count for ANY
    // input). One value drives the file pre-allocation, the nodes_ reservation
    // (no mid-build reallocation under OpenMP), and the end-of-build safety check.
    // skeleton nodes = root(1) + 8 oct0 nodes + up to SECT_COUNT sector roots.
    // Ora che si conosce sectCounts[] (quanti punti sono finiti in ciascun
    // settore, contati durante il pass 1), si può stimare quanti nodi
    // dell'octree serviranno IN TOTALE, sommando il limite per ogni singolo
    // settore (ognuno verrà costruito come un sotto-octree indipendente nel
    // pass 2) più i nodi "scheletro" (root + 8 nodi di livello 1).
    uint64_t maxNodes = 1 + 8 + static_cast<uint64_t>(SECT_COUNT);
    for (int i = 0; i < SECT_COUNT; ++i)
        maxNodes += treeNodeBound(sectCounts[i], SPLIT_DEPTH);
    maxNodes = std::max(maxNodes, uint64_t{4096});
    uint64_t dataBase = sizeof(OocHeader) + maxNodes * sizeof(NodeDesc);
    dataBase = (dataBase + 63) & ~uint64_t{63};

    std::ofstream outF(outPath.toStdString(), std::ios::binary | std::ios::trunc);
    if (!outF) {
        if (error) *error = "Cannot create: " + outPath;
        return false;
    }
    {
        OocHeader zh{}; outF.write(reinterpret_cast<const char*>(&zh), sizeof(zh));
        NodeDesc  zn{};
        for (uint64_t i = 0; i < maxNodes; ++i)
            outF.write(reinterpret_cast<const char*>(&zn), sizeof(zn));
        uint64_t pos = sizeof(OocHeader) + maxNodes * sizeof(NodeDesc);
        while (pos < dataBase) { outF.put('\0'); ++pos; }
    }

    nodes_.clear();
    nodes_.reserve(static_cast<size_t>(maxNodes));
    outFile_          = &outF;
    buildWriteOffset_ = dataBase;

    // ── Allocate root (level 0) and 8 level-1 intermediate nodes ─────────────
    // All octree indices are stable because nodes_ is pre-reserved to maxNodes
    // (no reallocation can occur, so index-based access is safe throughout).
    // Root e nodi di livello 1 sono lo "scheletro" fisso dell'octree finale:
    // corrispondono esattamente alla stessa griglia oct0/oct1 usata per
    // smistare i punti nel pass 1 (per questo la geometria coincide bit a bit
    // con quella calcolata sopra per il binning).
    int rootIdx = allocNode(nodes_);
    std::memcpy(nodes_[rootIdx].bmin, bmin, 12);
    std::memcpy(nodes_[rootIdx].bmax, bmax, 12);
    nodes_[rootIdx].level = 0;

    int oct0NodeIdx[8];
    for (int oct0 = 0; oct0 < 8; ++oct0) {
        float b1min[3], b1max[3];
        b1min[0]=(oct0&1)?cx0:bmin[0]; b1max[0]=(oct0&1)?bmax[0]:cx0;
        b1min[1]=(oct0&2)?cy0:bmin[1]; b1max[1]=(oct0&2)?bmax[1]:cy0;
        b1min[2]=(oct0&4)?cz0:bmin[2]; b1max[2]=(oct0&4)?bmax[2]:cz0;
        oct0NodeIdx[oct0] = allocNode(nodes_);
        std::memcpy(nodes_[oct0NodeIdx[oct0]].bmin, b1min, 12);
        std::memcpy(nodes_[oct0NodeIdx[oct0]].bmax, b1max, 12);
        nodes_[oct0NodeIdx[oct0]].level = 1;
    }

    // ── Pass 2: build each sector's subtree, assemble the 2-level skeleton ───
    // rootSample raccoglie un sottocampione di punti (max INTERNAL_MAX) da
    // mostrare quando la camera vede l'intera nuvola da lontano: senza questo
    // il nodo radice sarebbe vuoto finché non si scende fin dentro un settore.
    std::vector<Point3f> rootSample;
    rootSample.reserve(INTERNAL_MAX);

    // Ciclo esterno sugli 8 ottanti di livello 0...
    for (int oct0 = 0; oct0 < 8; ++oct0) {
        float b1min[3], b1max[3];
        b1min[0]=(oct0&1)?cx0:bmin[0]; b1max[0]=(oct0&1)?bmax[0]:cx0;
        b1min[1]=(oct0&2)?cy0:bmin[1]; b1max[1]=(oct0&2)?bmax[1]:cy0;
        b1min[2]=(oct0&4)?cz0:bmin[2]; b1max[2]=(oct0&4)?bmax[2]:cz0;

        // ...campione per il nodo intermedio di livello 1 di QUESTO ottante:
        // stessa idea di rootSample ma un passo più in basso nell'albero.
        std::vector<Point3f> oct0Sample;
        oct0Sample.reserve(INTERNAL_MAX);

        // ...e ciclo interno sugli 8 sotto-ottanti: insieme, oct0*8+oct1
        // ripercorre esattamente gli stessi 64 "sect" usati nel pass 1, quindi
        // ad ogni iterazione corrisponde ESATTAMENTE UN file temporaneo.
        for (int oct1 = 0; oct1 < 8; ++oct1) {
            const int sect = oct0 * 8 + oct1;

            float b2min[3], b2max[3];
            b2min[0]=(oct1&1)?cx1[oct0]:b1min[0]; b2max[0]=(oct1&1)?b1max[0]:cx1[oct0];
            b2min[1]=(oct1&2)?cy1[oct0]:b1min[1]; b2max[1]=(oct1&2)?b1max[1]:cy1[oct0];
            b2min[2]=(oct1&4)?cz1[oct0]:b1min[2]; b2max[2]=(oct1&4)?b1max[2]:cz1[oct0];

            // Load sector file into RAM (peak ≈ sector_size × 2 in buildNode)
            // Qui, e SOLO qui, un settore viene caricato interamente in RAM:
            // essendo uno dei 64 pezzi in cui è stato diviso il file di
            // partenza, pesa una frazione (tipicamente 1/64) della nuvola
            // intera. Finito questo blocco {..}, sectPts esce di scope più
            // sotto e la RAM del settore precedente è già stata liberata
            // prima di caricare il prossimo.
            std::vector<Point3f> sectPts;
            {
                std::ifstream sf(
                    (tmpDir.path() + QString("/%1.bin").arg(sect)).toStdString(),
                    std::ios::binary);
                if (!sf) continue;
                sf.seekg(0, std::ios::end);
                const auto fileBytes = static_cast<size_t>(sf.tellg());
                if (fileBytes == 0) continue;   // settore senza punti (zona vuota della nuvola)
                sf.seekg(0);
                sectPts.resize(fileBytes / sizeof(Point3f));
                sf.read(reinterpret_cast<char*>(sectPts.data()),
                        static_cast<std::streamsize>(fileBytes));
            }
            if (sectPts.empty()) continue;

            qInfo() << "  sector" << sect << ":" << sectPts.size() << "pts";

            // Collect proportional subsample for the oct0 intermediate node
            {
                // Keep an oct0-level representative set bounded by INTERNAL_MAX.
                // Si prende un punto ogni "stride" (campionamento a passo
                // fisso, non casuale) finché il campione dell'ottante non
                // raggiunge INTERNAL_MAX punti: è economico (una sola
                // scansione, nessun sort) e dà una copertura ragionevolmente
                // uniforme del settore.
                int64_t stride = std::max<int64_t>(1,
                    static_cast<int64_t>(sectPts.size()) * 8 / INTERNAL_MAX);
                for (int64_t i = 0; i < static_cast<int64_t>(sectPts.size())
                                && static_cast<int>(oct0Sample.size()) < INTERNAL_MAX;
                     i += stride)
                    oct0Sample.push_back(sectPts[static_cast<size_t>(i)]);
            }

            // Build sector subtree starting at depth SPLIT_DEPTH
            // Qui il settore diventa un vero sotto-octree: si alloca un nodo
            // (sectNodeIdx), lo si aggancia come figlio del nodo di livello 1
            // (oct0NodeIdx[oct0]) all'indice oct1, e si richiama la STESSA
            // buildNode() ricorsiva usata per il caso "piccolo" non-streaming
            // — da questo punto in poi il settore viene trattato come una
            // nuvola indipendente, con la sua bbox b2min/b2max e i suoi punti
            // sectPts, senza sapere nulla degli altri 63 settori.
            int sectNodeIdx = allocNode(nodes_);
            nodes_[oct0NodeIdx[oct0]].childIdx[oct1] = sectNodeIdx;
            nodes_[oct0NodeIdx[oct0]].childMask |= static_cast<uint8_t>(1 << oct1);

            if (!buildNode(sectPts, b2min, b2max, SPLIT_DEPTH, sectNodeIdx)) {
                outFile_ = nullptr;
                if (error) *error = QString("buildNode failed for sector %1").arg(sect);
                return false;
            }
            // sectPts is now empty (capacity freed inside buildNode); its stack
            // frame is also destroyed here at the end of the oct1 loop body.
        }

        if (nodes_[oct0NodeIdx[oct0]].childMask == 0) continue; // empty octant

        // Write oct0 intermediate node sample
        // Finiti tutti gli 8 sotto-ottanti di questo oct0: si scrive su disco
        // il campione oct0Sample raccolto sopra, come payload del nodo di
        // livello 1 (i nodi intermedi, a differenza delle foglie, contengono
        // solo un sottocampione rappresentativo, non tutti i punti).
        nodes_[oct0NodeIdx[oct0]].pointCount = static_cast<uint32_t>(oct0Sample.size());
        nodes_[oct0NodeIdx[oct0]].dataOffset = buildWriteOffset_;
        if (!oct0Sample.empty()) {
            outF.write(reinterpret_cast<const char*>(oct0Sample.data()),
                       static_cast<std::streamsize>(oct0Sample.size() * sizeof(Point3f)));
            buildWriteOffset_ += static_cast<uint64_t>(oct0Sample.size() * sizeof(Point3f));
        }

        // Register oct0 node as child of root
        nodes_[rootIdx].childIdx[oct0] = oct0NodeIdx[oct0];
        nodes_[rootIdx].childMask     |= static_cast<uint8_t>(1 << oct0);

        // Collect subsample from oct0 for root node
        // Stesso campionamento a passo fisso di sopra, ma un livello più su:
        // dal campione dell'ottante (oct0Sample) si estrae un sotto-campione
        // ancora più piccolo da proporre alla radice.
        {
            int stride = std::max(1, static_cast<int>(oct0Sample.size()) * 8 / INTERNAL_MAX);
            for (int i = 0; i < static_cast<int>(oct0Sample.size())
                            && static_cast<int>(rootSample.size()) < INTERNAL_MAX;
                 i += stride)
                rootSample.push_back(oct0Sample[i]);
        }
    }

    // ── Write root node sample ────────────────────────────────────────────────
    // Ultimo pezzo di payload scritto: il campione della radice, raccolto
    // ottante per ottante nel ciclo sopra. Con questo il file .ooc contiene
    // ora TUTTI i punti (nei nodi foglia, scritti da buildNode) più i
    // campioni via via più grossolani nei nodi intermedi e nella radice.
    nodes_[rootIdx].pointCount = static_cast<uint32_t>(rootSample.size());
    nodes_[rootIdx].dataOffset = buildWriteOffset_;
    outF.write(reinterpret_cast<const char*>(rootSample.data()),
               static_cast<std::streamsize>(rootSample.size() * sizeof(Point3f)));
    buildWriteOffset_ += static_cast<uint64_t>(rootSample.size() * sizeof(Point3f));
    outFile_ = nullptr;

    // ── Finalise: seek back and write real header + node array ───────────────
    // All'inizio della funzione era stato scritto un header/blocco-nodi
    // "placeholder" (tutto a zero) solo per riservare lo spazio su disco
    // (dataBase). Ora che l'albero è completo si torna all'inizio del file
    // (seekp(0)) e si sovrascrive con l'header vero e l'array reale dei nodi
    // — i dati dei punti, già scritti via via da buildNode/oct0Sample/
    // rootSample, restano dove sono: solo l'indice cambia.
    hdr_.nodeCount = static_cast<uint32_t>(nodes_.size());
    if (nodes_.size() > maxNodes) {
        if (error) *error = "Node count exceeded estimate during streaming build";
        return false;
    }

    outF.seekp(0);
    outF.write(reinterpret_cast<const char*>(&hdr_), sizeof(hdr_));
    for (const auto& nd : nodes_)
        outF.write(reinterpret_cast<const char*>(&nd), sizeof(nd));

    if (!outF.good()) {
        if (error) *error = "I/O error finalising " + outPath;
        return false;
    }

    path_ = outPath;
    qInfo() << "buildStreaming done: nodes=" << nodes_.size()
            << "written=" << buildWriteOffset_ / (1024*1024) << "MB";
    return true;
}

// ── OocCloud::load ───────────────────────────────────────────────────────────

bool OocCloud::load(const QString& path)
{
    // ── Release any previous mapping ─────────────────────────────────────────
    unmapFile();

    // ── Read header and node descriptors ─────────────────────────────────────
    std::ifstream f(path.toStdString(), std::ios::binary);
    if (!f) { qWarning() << "Cannot open" << path; return false; }

    f.read(reinterpret_cast<char*>(&hdr_), sizeof(hdr_));
    if (hdr_.magic != OOC_MAGIC) {
        qWarning() << "Bad magic in" << path;
        return false;
    }

    nodes_.resize(hdr_.nodeCount);
    f.read(reinterpret_cast<char*>(nodes_.data()),
           static_cast<std::streamsize>(hdr_.nodeCount * sizeof(NodeDesc)));
    f.close();

        // At this point, nodes_ is a compact on-disk mirror in RAM:
        // each descriptor has child topology + bbox + point blob location.

    // ── Build parent-index map (O(N), ~150 KB for 38 k nodes) ───────────────
    // parentOf_[child] = parent enables constant-time upward traversal.
    parentOf_.assign(hdr_.nodeCount, -1);
    for (int i = 0; i < static_cast<int>(hdr_.nodeCount); ++i)
        for (int c = 0; c < 8; ++c)
            if (nodes_[i].childIdx[c] >= 0)
                parentOf_[nodes_[i].childIdx[c]] = i;

    path_ = path;

    // ── Memory-map the entire file ────────────────────────────────────────────
    // After this, loadNodeData() becomes a plain memcpy — no per-call syscalls.
    if (!mapFile(path))
        qWarning() << "mmap failed, falling back to per-call file I/O";

    qInfo() << "Loaded cloud:" << hdr_.totalPoints << "pts,"
            << hdr_.nodeCount << "nodes, mmap="
            << (mappedFile_ ? "yes" : "no") << "from" << path;
    return true;
}

// ── OocCloud::loadNodeData ───────────────────────────────────────────────────
// Thread-safe.
// Fast path (mmap available): plain memcpy, zero syscalls.
// Fallback: opens its own file descriptor per call.

bool OocCloud::loadNodeData(int nodeIdx, std::vector<Point3f>& out) const
{
    // NodeDesc stores where a node's point blob lives in the .ooc file.
    // nodeIdx is therefore both a topology handle and an I/O descriptor key.
    const NodeDesc& nd = nodes_[nodeIdx];
    out.resize(nd.pointCount);
    if (nd.pointCount == 0) return true;

    const size_t bytes = nd.pointCount * sizeof(Point3f);

    if (mappedFile_) {
        // Fast path: copy directly from mapped bytes (no seek/read syscall).
        std::memcpy(out.data(),
                    static_cast<const char*>(mappedFile_) + nd.dataOffset,
                    bytes);
        return true;
    }

    // Fallback: per-call file I/O
    std::ifstream f(path_.toStdString(), std::ios::binary);
    if (!f) return false;
    f.seekg(static_cast<std::streamoff>(nd.dataOffset));
    f.read(reinterpret_cast<char*>(out.data()),
           static_cast<std::streamsize>(bytes));
    return f.good();
}

// ── OocCloud::nodeDataView ───────────────────────────────────────────────────
// Returns a direct pointer into the mmap'd file — zero-copy access.
// The caller must not write through this pointer or retain it past the next load().

const Point3f* OocCloud::nodeDataView(int nodeIdx) const
{
    if (!mappedFile_) return nullptr;
    // Zero-copy pointer into mapped bytes; caller reads directly from file-backed
    // memory. This is ideal for transient visualization queries.
    return reinterpret_cast<const Point3f*>(
        static_cast<const char*>(mappedFile_) + nodes_[nodeIdx].dataOffset);
}
