#include "OocCloud.h"
#include "CloudReader.h"
#include "MainWindow.h"
#include <QApplication>
#include <QSurfaceFormat>
#include <QVTKOpenGLNativeWidget.h>
#include <QFileDialog>
#include <QFileInfo>
#include <QProgressDialog>
#include <QMessageBox>
#include <QtConcurrent/QtConcurrent>
#include <QFuture>
#include <random>
#include <cmath>

// ── Synthetic demo cloud ───────────────────────────────────────────────────
//   Three recognisable shapes so lasso selection is easy to test.
static void generateDemo(const QString& oocPath, int nPoints = 2'000'000)
{
    qInfo() << "Generating synthetic demo:" << nPoints << "pts →" << oocPath;
    std::vector<Point3f> pts;
    pts.reserve(nPoints);

    std::mt19937 rng(42);
    std::uniform_real_distribution<float> U(0.f, 1.f);
    std::normal_distribution<float>       N(0.f, 1.f);

    const int nSphere = nPoints * 50 / 100;
    const int nPlane  = nPoints * 30 / 100;
    const int nBox    = nPoints - nSphere - nPlane;

    // Sphere: radius 8, blue(south) → red(north)
    for (int i = 0; i < nSphere; ) {
        float x = N(rng), y = N(rng), z = N(rng);
        float r = std::sqrt(x*x+y*y+z*z);
        if (r < 1e-6f) continue;
        x *= 8.f/r; y *= 8.f/r; z *= 8.f/r;
        float t = (z+8.f)/16.f;
        pts.push_back({x, y, z, uint8_t(255*(1-t)), 60, uint8_t(255*t), 0});
        ++i;
    }
    // Ground plane: z ≈ -9, grey-green
    for (int i = 0; i < nPlane; ++i) {
        float x = (U(rng)-.5f)*40, y = (U(rng)-.5f)*40;
        float z = -9.f + (U(rng)-.5f)*.3f;
        pts.push_back({x, y, z, 80, 110, 60, 0});
    }
    // Box offset right, light blue
    for (int i = 0; i < nBox; ++i)
        pts.push_back({10+U(rng)*5, -2.5f+U(rng)*5, -9+U(rng)*9, 80, 170, 220, 0});

    OocCloud c; c.build(oocPath, std::move(pts));
}

// ── Convert LAS/E57 → .ooc with progress dialog ────────────────────────────
//   Returns the resulting .ooc path, or {} on failure.
//   Automatically uses streaming build for files whose estimated RAM usage
//   exceeds STREAM_THRESHOLD_BYTES (~1.5 GB), so that multi-GB clouds are
//   binned into sector temp files and never fully loaded into RAM.
QString importWithProgress(const QString& srcPath, QWidget* parent)
{
    // Il file .ooc di destinazione viene messo nella stessa cartella del
    // sorgente, con lo stesso nome ma estensione .ooc (es. scan.las -> scan.ooc).
    QString oocPath = QFileInfo(srcPath).path() + "/" +
                      QFileInfo(srcPath).completeBaseName() + ".ooc";

    if (QFileInfo::exists(oocPath)) {
        // Se un .ooc con lo stesso nome esiste già, chiedi all'utente se
        // riutilizzarlo (evita di rileggere/riconvertire un file magari enorme)
        // oppure rifare l'import da zero dal sorgente originale.
        auto btn = QMessageBox::question(parent, "Re-import?",
            QString("%1 already exists. Use it?\n(No = re-read source file)")
                .arg(QFileInfo(oocPath).fileName()));
        if (btn == QMessageBox::Yes) return oocPath;
    }

    // Legge solo l'header del file (bounding box + conteggio punti stimato),
    // senza caricare i punti veri e propri: operazione quasi istantanea anche
    // su file multi-GB. Serve a decidere la strategia di lettura sotto.
    BboxInfo bbox = CloudReader::peekBbox(srcPath);

    // Se la stima di RAM necessaria per tenere tutti i punti in memoria
    // (nPunti * sizeof(Point3f), 16 byte a punto) supera ~1.5 GB, si passa
    // alla modalità "streaming": i punti vengono via via smistati in settori
    // su file temporanei invece che accumulati tutti in un vettore.
    // Esempio: un LAS da 1.28 miliardi di punti pesa ~20.5 GB in RAM se
    // caricato interamente -> streaming obbligatorio.
    constexpr int64_t STREAM_THRESHOLD_BYTES = 1'500'000'000LL;
    bool useStreaming = bbox.valid
        && bbox.estimatedPoints * static_cast<int64_t>(sizeof(Point3f))
           > STREAM_THRESHOLD_BYTES;

    // Dialog di progresso modale (blocca l'interazione col resto della UI
    // finché l'import non finisce o l'utente preme Cancel).
    QProgressDialog dlg(
        "Reading " + QFileInfo(srcPath).fileName() + "…",
        "Cancel", 0, 100, parent);
    dlg.setWindowModality(Qt::ApplicationModal);
    dlg.setMinimumDuration(0);
    dlg.show();
    QApplication::processEvents();   // forza il primo repaint del dialog

    // Contatori condivisi tra il thread di lavoro (lambda sotto) e il thread
    // UI che li legge nel ciclo di polling più in basso: devono essere
    // atomici perché letti/scritti da thread diversi senza lock.
    std::atomic<int64_t> readPts{0}, totalPts{1};
    std::atomic<bool>    inBuildPhase{false};
    QString err; bool ok = false;

    // Tutto il lavoro pesante (lettura file + costruzione dell'octree .ooc)
    // gira su un thread separato del pool Qt, per non bloccare l'event loop
    // e permettere al dialog di progresso di restare reattivo.
    QFuture<void> fut = QtConcurrent::run([&] {
        OocCloud tmpCloud;

        if (useStreaming) {
            // readerFn adatta CloudReader::read (che notifica batch letti)
            // all'interfaccia attesa da buildStreaming: ad ogni batch
            // aggiorna i contatori di progresso e poi inoltra il batch al
            // callback "cb" che OocCloud usa per smistarlo nel settore giusto.
            auto readerFn = [&](OocCloud::BatchCb cb, QString* e) {
                return CloudReader::read(srcPath,
                    [&](std::vector<Point3f>&& batch, int64_t total) {
                        if (total > 0) totalPts.store(total);
                        readPts.fetch_add(static_cast<int64_t>(batch.size()));
                        cb(std::move(batch), total);
                    }, e);
            };
            // Legge e costruisce l'octree "a settori" senza mai tenere tutti
            // i punti in RAM contemporaneamente: usa bbox.bmin/bmax (già noti
            // dal peek) per pre-partizionare lo spazio nei settori.
            ok = tmpCloud.buildStreaming(oocPath, bbox.bmin, bbox.bmax,
                                        readerFn, &err);
        } else {
            // Caso "piccolo": si accumulano tutti i punti in un unico
            // vettore in RAM, poi si costruisce l'octree in un solo colpo.
            std::vector<Point3f> allPts;
            if (bbox.estimatedPoints > 0)
                allPts.reserve(static_cast<size_t>(bbox.estimatedPoints));  // evita riallocazioni

            // Fase 1: lettura. Ogni batch ricevuto dal reader viene spostato
            // (move, non copiato) in coda ad allPts.
            ok = CloudReader::read(srcPath,
                [&](std::vector<Point3f>&& batch, int64_t total) {
                    if (total > 0) totalPts.store(total);
                    readPts.fetch_add(static_cast<int64_t>(batch.size()));
                    allPts.insert(allPts.end(),
                                  std::make_move_iterator(batch.begin()),
                                  std::make_move_iterator(batch.end()));
                }, &err);

            // Fase 2: costruzione dell'octree .ooc a partire dai punti letti
            // (solo se la lettura è andata a buon fine e ci sono punti).
            if (ok && !allPts.empty()) {
                inBuildPhase.store(true);   // segnala alla UI di mostrare "Building octree…"
                ok = tmpCloud.build(oocPath, std::move(allPts));
                if (!ok) err = "OocCloud::build() failed";
            }
        }
    });

    // Ciclo di polling sul thread UI: finché il future è in esecuzione,
    // processa gli eventi Qt (per tenere il dialog vivo/cliccabile) e
    // aggiorna la barra di progresso in base alla fase corrente.
    while (fut.isRunning()) {
        QApplication::processEvents(QEventLoop::AllEvents, 30);   // 30 ms di respiro alla UI
        if (dlg.wasCanceled()) { fut.waitForFinished(); return {}; }  // annullato dall'utente
        if (inBuildPhase.load()) {
            // Costruzione octree in corso (solo ramo non-streaming): non c'è
            // un progresso granulare, si mostra una percentuale fissa.
            dlg.setLabelText("Building octree…");
            dlg.setValue(85);
        } else if (useStreaming) {
            // Streaming: lettura e costruzione procedono insieme, quindi la
            // barra arriva solo fino al 95% (il resto è il flush finale).
            dlg.setLabelText("Streaming & building…");
            auto tot = totalPts.load();
            dlg.setValue(tot > 0 ? int(readPts.load() * 95 / tot) : 0);
        } else {
            // Non-streaming, fase di sola lettura: arriva fino all'80%,
            // il restante 20% è la build che segue.
            auto tot = totalPts.load();
            dlg.setValue(tot > 0 ? int(readPts.load() * 80 / tot) : 0);
        }
    }
    fut.waitForFinished();   // per sicurezza: assicura la join del thread

    if (!ok) {
        // Import fallito (errore di lettura o di build): mostra il motivo
        // all'utente e ritorna stringa vuota per segnalare il fallimento.
        QMessageBox::critical(parent, "Import error",
            err.isEmpty() ? "Unknown error" : err);
        return {};
    }

    dlg.setValue(100);
    return oocPath;   // percorso del .ooc pronto per essere aperto/caricato
}

// ── main ──────────────────────────────────────────────────────────────────
int main(int argc, char* argv[])
{
    // Il formato di superficie OpenGL va impostato come default PRIMA di
    // creare QApplication, altrimenti QVTKOpenGLNativeWidget non lo rispetta.
    QSurfaceFormat fmt = QVTKOpenGLNativeWidget::defaultFormat();
    fmt.setSamples(0);   // niente MSAA: il point cloud usa il proprio antialiasing/LOD
    QSurfaceFormat::setDefaultFormat(fmt);

    QApplication app(argc, argv);
    app.setApplicationName("OocViewer");

    // oocPath è l'obiettivo di tutto il blocco che segue: alla fine deve
    // contenere il percorso di un file .ooc valido e pronto da aprire.
    QString oocPath;

    if (argc > 1) {
        // ── Percorso passato da riga di comando ──────────────────────────
        QString arg = argv[1];
        if (QFileInfo(arg).suffix().toLower() == "ooc") {
            // Già un .ooc: nessun import necessario, si usa direttamente.
            oocPath = arg;
        } else if (CloudReader::canRead(arg)) {
            // Formato sorgente supportato (LAS/E57/LAZ): lo importa mostrando
            // il dialog di progresso e ottiene il .ooc risultante.
            oocPath = importWithProgress(arg, nullptr);
        } else {
            // Estensione non riconosciuta (o supporto non compilato, es. E57
            // senza HAVE_E57): avvisa e termina.
            QMessageBox::critical(nullptr, "Unsupported format",
                "Supported: .ooc  .las"
#ifdef HAVE_E57
                "  .e57"
#endif
#ifdef HAVE_PDAL
                "  .laz"
#endif
            );
            return 1;
        }
    } else {
        // ── Nessun argomento: apri una finestra di selezione file ───────
        // Il filtro elenca solo i formati realmente disponibili in questa
        // build (E57/LAZ compaiono solo se le relative librerie sono attive).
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
            ";;Synthetic demo (open to generate)";

        QString chosen = QFileDialog::getOpenFileName(
            nullptr, "Open point cloud", {}, filter);

        if (chosen.isEmpty()) {
            // Utente ha annullato il dialog: invece di uscire, genera (se non
            // già presente) e apre una nuvola sintetica dimostrativa.
            oocPath = "demo.ooc";
            if (!QFileInfo::exists(oocPath)) generateDemo(oocPath);
        } else {
            // File scelto: se è già .ooc lo si usa com'è, altrimenti va
            // importato (lettura sorgente + costruzione octree) prima.
            QString ext = QFileInfo(chosen).suffix().toLower();
            oocPath = (ext == "ooc") ? chosen : importWithProgress(chosen, nullptr);
        }
    }

    // oocPath vuoto significa import fallito o annullato: non c'è nulla da
    // mostrare, quindi si esce con codice di errore.
    if (oocPath.isEmpty()) return 1;

    // A questo punto sul disco esiste un .ooc valido, ma la nuvola di punti
    // NON è ancora stata caricata in memoria: il caricamento vero e proprio
    // (mmap dell'indice + dei nodi) avviene dentro il costruttore di
    // MainWindow, che chiama OocCloud::load(oocPath) (vedi MainWindow.cpp).
    MainWindow win(oocPath);
    win.resize(1280, 800);
    win.show();
    return app.exec();
}
