#include "OocCloud.h"
#include "ICloudSource.h"
#include "BuildMetrics.h"
#include "CloudBenchmark.h"
#include "CloudReader.h"
#include "CloudWriter.h"
#include "MainWindow.h"
#include "FlowProgressDialog.h"
#include "RustImporter.h"
#include "Registration.h"
#include "PointMask.h"
#include "SourceExport.h"
#include "SourceExportDialog.h"
#include "PsVersion.h"
#include "SplashScreen.h"
#include <QThread>
#include <QTimer>
#include "AlignDialog.h"
#ifdef __APPLE__
#include "MacApp.h"
#endif
#include <QApplication>
#include <QIcon>
#include <QTextStream>
#include <QSurfaceFormat>
#include <QVTKOpenGLNativeWidget.h>
#include <QFileDialog>
#include <QFileInfo>
#include <QProgressDialog>
#include <QMessageBox>
#include <QtConcurrent/QtConcurrent>
#include <QFuture>
#include <QFile>
#include <QRegularExpression>
#include <QDir>
#include <QSettings>
#include <QStandardPaths>
#include <array>
#include <random>
#include <cmath>
#include <chrono>
#include <limits>
#include <memory>

// ── Synthetic demo cloud ───────────────────────────────────────────────────
//   Three recognisable shapes so lasso selection is easy to test.
static void generateDemo(const QString& oocPath, int nPoints = 2'000'000)
{
    qInfo() << "Generating synthetic demo:" << nPoints << "pts →" << oocPath;
    // Geometry only: a synthetic cloud has no source file to be faithful to.
    PointSet set;
    std::vector<Point3f>& pts = set.xyz;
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

    OocCloud c; c.build(oocPath, std::move(set));
}

// ── Convert LAS/E57 → .ooc with progress dialog ────────────────────────────
//   Returns the resulting .ooc path, or {} on failure.
//   Automatically uses streaming build for files whose estimated RAM usage
//   exceeds STREAM_THRESHOLD_BYTES (~1.5 GB), so that multi-GB clouds are
//   binned into sector temp files and never fully loaded into RAM.
QString importWithProgress(const QString& srcPath, QWidget* parent,
                           bool preserveSourceOrder)
{
    QString oocPath = chooseImportDestination(parent, srcPath);
    if (oocPath.isEmpty()) return {};

    if (QFileInfo::exists(oocPath)) {
        // Se un .ooc con lo stesso nome esiste già, chiedi all'utente se
        // riutilizzarlo (evita di rileggere/riconvertire un file magari enorme)
        // oppure rifare l'import da zero dal sorgente originale.
        auto btn = QMessageBox::question(parent, "Re-import?",
            QString("%1 already exists. Use it?\n(No = re-read source file)")
                .arg(QFileInfo(oocPath).fileName()));
        if (btn == QMessageBox::Yes) return oocPath;
    }
    if (!checkNewCloudSidecars(parent, oocPath)) return {};

    // Tempo e picco di RSS di ogni fase dell'import, stampati a stdout alla
    // fine (stesso report di `--import`). Creato dopo la domanda "Re-import?"
    // così l'attesa dell'utente non finisce nei tempi; vive fino al termine del
    // thread di lavoro, che ne marca le fasi.
    BuildMetrics metrics;

    // ── Rust importer (default for .las / .e57) ──────────────────────────────
    //   Same file, same dialog, same report: only the code doing the reading
    //   and the writing differs. It picks streaming vs in-memory itself, with
    //   the same rule as CloudReader::shouldUseStreaming below.
    if (RustImporter::shouldUse(srcPath)) {
        FlowProgressDialog dlg("Importing " + QFileInfo(srcPath).fileName(), parent);
        dlg.setLabelText("Reading file headers…");
        dlg.setValue(-1);
        dlg.setWindowModality(Qt::ApplicationModal);
        dlg.show();
        QApplication::processEvents();

        ImportProgress       progress;
        std::atomic<bool>    cancel{false};
        QString err; bool ok = false;
        RustImporter::Result res;
        QFuture<void> fut = QtConcurrent::run([&] {
            ok = RustImporter::importFile(srcPath, oocPath, OocBuildParams{},
                preserveSourceOrder, RustImporter::Mode::Auto,
                [&](int64_t done, int64_t total) {
                    progress.onProgress(done, total);
                    return !cancel.load();
                }, &metrics, &res, &err,
                [&](const QString& p) { progress.onPhase(p); });
        });
        while (fut.isRunning()) {
            QApplication::processEvents(QEventLoop::AllEvents, 30);
            if (dlg.wasCanceled()) cancel.store(true);   // keeps animating until the worker stops
            progress.update(dlg);
        }
        fut.waitForFinished();
        metrics.finish();
        if (dlg.wasCanceled()) return {};
        if (!ok) {
            QMessageBox::critical(parent, "Import error", err.isEmpty() ? "Unknown error" : err);
            return {};
        }
        dlg.setValue(100);
        QTextStream(stdout) << "imported " << QFileInfo(srcPath).fileName() << " ["
                            << (res.streaming ? "streaming" : "in-memory") << ", rust]\n\n"
                            << metrics.report() << Qt::flush;
        return oocPath;
    }

    BuildMetrics::mark(&metrics, "probe source");

    // Legge solo l'header del file (bounding box + conteggio punti stimato),
    // senza caricare i punti veri e propri: operazione quasi istantanea anche
    // su file multi-GB. Serve a decidere la strategia di lettura sotto.
    BboxInfo bbox;

    // Header-only probe of everything the source knows about itself: origin,
    // per-point attribute schema, and the metadata blobs (LAS header/VLRs,
    // E57 XML and scan table) that make the resulting .ooc exportable. Cheap
    // on any file size, and shared unchanged by the reader and the builder.
    OocSourceInfo src;
    // Header reads of an E57 (XML, embedded images) can take seconds: done off
    // the UI thread behind the "working" animation rather than frozen.
    runWithFlow(parent, "Opening " + QFileInfo(srcPath).fileName(), "Reading file headers…", [&] {
        bbox = CloudReader::peekBbox(srcPath);
        src  = CloudReader::probeSource(srcPath, preserveSourceOrder);
    }, 150, nullptr, kProbeShare);

    // Confronta la RAM necessaria per tenere tutti i punti in memoria
    // (nPunti * sizeof(Point3f), 16 byte a punto) con la memoria disponibile
    // sul sistema in questo momento (non il totale installato): se non basta
    // (con un margine di sicurezza), si passa alla modalità "streaming", che
    // smista i punti in settori su file temporanei invece di accumularli
    // tutti in un vettore.
    // Il costo per punto ora è geometria PIÙ attributi: passare solo
    // sizeof(Point3f) sottostimerebbe di 3× un import LAS e sceglierebbe il
    // ramo in-memory per un file che non ci sta.
    bool useStreaming = CloudReader::shouldUseStreaming(
        bbox, static_cast<uint32_t>(sizeof(Point3f)) + src.attrRecordStride());

    // Dialog di progresso modale (blocca l'interazione col resto della UI
    // finché l'import non finisce o l'utente preme Cancel).
    FlowProgressDialog dlg("Importing " + QFileInfo(srcPath).fileName(), parent);
    dlg.setLabelText("Reading points…");
    dlg.setValue(-1);
    dlg.setWindowModality(Qt::ApplicationModal);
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
        tmpCloud.setMetrics(&metrics);   // il builder marca le sue fasi da solo

        if (useStreaming) {
            // readerFn adatta CloudReader::read (che notifica batch letti)
            // all'interfaccia attesa da buildStreaming: ad ogni batch
            // aggiorna i contatori di progresso e poi inoltra il batch al
            // callback "cb" che OocCloud usa per smistarlo nel settore giusto.
            auto readerFn = [&](OocCloud::BatchCb cb, QString* e) {
                return CloudReader::read(srcPath, src,
                    [&](PointSet&& batch, int64_t total) {
                        if (total > 0) totalPts.store(total);
                        readPts.fetch_add(static_cast<int64_t>(batch.size()));
                        cb(std::move(batch), total);
                    }, e);
            };
            // Legge e costruisce l'octree "a settori" senza mai tenere tutti
            // i punti in RAM contemporaneamente: usa bbox.bmin/bmax (già noti
            // dal peek) per pre-partizionare lo spazio nei settori.
            ok = tmpCloud.buildStreaming(oocPath, bbox.bmin, bbox.bmax,
                                        readerFn, &err, OocBuildParams{}, src,
                                        CloudReader::pointDecoder(srcPath, src),
                                        CloudReader::prescan(srcPath, src));
        } else {
            // Caso "piccolo": si accumulano tutti i punti in un unico
            // PointSet in RAM, poi si costruisce l'octree in un solo colpo.
            PointSet allPts;
            allPts.stride = src.attrRecordStride();
            if (bbox.estimatedPoints > 0)
                allPts.reserve(static_cast<size_t>(bbox.estimatedPoints));  // evita riallocazioni

            // Fase 1: lettura. Ogni batch ricevuto dal reader viene accodato
            // ad allPts, punti e attributi insieme.
            BuildMetrics::mark(&metrics, "read");
            ok = CloudReader::read(srcPath, src,
                [&](PointSet&& batch, int64_t total) {
                    if (total > 0) totalPts.store(total);
                    readPts.fetch_add(static_cast<int64_t>(batch.size()));
                    allPts.xyz.insert(allPts.xyz.end(),
                                      batch.xyz.begin(), batch.xyz.end());
                    if (allPts.stride)
                        allPts.attr.insert(allPts.attr.end(),
                                           batch.attr.begin(), batch.attr.end());
                }, &err);

            // Fase 2: costruzione dell'octree .ooc a partire dai punti letti
            // (solo se la lettura è andata a buon fine e ci sono punti).
            if (ok && !allPts.empty()) {
                inBuildPhase.store(true);   // segnala alla UI di mostrare "Building octree…"
                ok = tmpCloud.build(oocPath, std::move(allPts), OocBuildParams{}, src);
                if (!ok) err = "OocCloud::build() failed";
            }
        }
    });

    // Ciclo di polling sul thread UI: finché il future è in esecuzione,
    // processa gli eventi Qt (per tenere il dialog vivo/cliccabile) e
    // aggiorna la barra di progresso in base alla fase corrente.
    while (fut.isRunning()) {
        QApplication::processEvents(QEventLoop::AllEvents, 30);   // 30 ms di respiro alla UI
        // Cancel: il lavoro C++ non si interrompe a metà, quindi il dialog
        // resta (animato, "Cancelling…") finché il thread non finisce.
        if (inBuildPhase.load()) {
            dlg.setLabelText("Building octree…");
            dlg.setValue(-1);                    // nessuna percentuale in questa fase
        } else {
            dlg.setLabelText(useStreaming ? "Streaming & building…" : "Reading points…");
            dlg.setProgress(readPts.load(), totalPts.load());
        }
    }
    fut.waitForFinished();   // per sicurezza: assicura la join del thread
    metrics.finish();
    if (dlg.wasCanceled()) return {};

    if (!ok) {
        // Import fallito (errore di lettura o di build): mostra il motivo
        // all'utente e ritorna stringa vuota per segnalare il fallimento.
        QMessageBox::critical(parent, "Import error",
            err.isEmpty() ? "Unknown error" : err);
        return {};
    }

    dlg.setValue(100);
    QTextStream(stdout) << "imported " << QFileInfo(srcPath).fileName() << " ["
                        << (useStreaming ? "streaming" : "in-memory") << "]\n\n"
                        << metrics.report() << Qt::flush;
    return oocPath;   // percorso del .ooc pronto per essere aperto/caricato
}

// ── Benchmark mode ────────────────────────────────────────────────────────
//   PointSilvaStudio --bench <file> [<file2> ...] [--repeat N] [--threads N]
//             [--budget N|0 per tutto] [--csv]
//
//   Opens each file with whichever backend its content calls for and runs the
//   same traversal against it. Passing two or more files — typically the
//   .ooc, .copc.laz, cloud.js and metadata.json built from one source —
//   additionally prints a side-by-side comparison of every file against the
//   first, which is the number that actually settles "is this storage
//   strategy worth its trade-offs on this data".
//
//   Runs headless (no window is created) so it can be scripted over a corpus.
static int runBenchMode(const QStringList& files, const BenchOptions& opt, bool csv)
{
    QTextStream out(stdout), err(stderr);
    std::vector<BenchResult> results;

    if (csv) out << benchCsvHeader() << "\n";

    for (const QString& f : files) {
        BenchResult r;
        QString e;
        if (!runCloudBenchmark(f, opt, r, &e)) {
            err << "bench: " << f << ": " << e << "\n";
            return 1;
        }
        results.push_back(r);
        out << (csv ? benchCsvRow(r) : formatBenchReport(r)) << "\n";
        out.flush();
    }

    // With more than one file, compare every subsequent result against the
    // first (baseline) rather than only handling the exactly-2-files case:
    // `--bench a.ooc b.copc.laz c.cloud.js d.metadata.json` prints 3
    // pairwise comparisons instead of silently dropping the extra two.
    if (!csv && results.size() >= 2) {
        for (int i = 1; i < results.size(); ++i)
            out << "\n" << formatBenchComparison(results[0], results[i]);
    }

    return 0;
}

// ── Import mode ───────────────────────────────────────────────────────────
//   PointSilvaStudio --import <source> [<out.ooc>]
//             [--internal-max N] [--leaf-max N] [--max-level N]
//
//   The GUI import path is driven by a progress dialog, which makes it useless
//   from a script. This is the same conversion with no UI attached, so a corpus
//   can be prepared — and the import cost itself timed — in a shell loop.
//   That cost is the half of the OOC1-vs-COPC trade-off the traversal benchmark
//   cannot see: COPC skips this step entirely.
//
//   The three octree parameters are exposed here as well as in the GUI
//   precisely so their effect can be SWEPT from a script and measured with
//   --bench, which is the only way to replace the empirical leafMax default
//   with a derived one. See OocBuildParams in OocCloud.h.
static int runImportMode(const QString& srcPath, QString dest,
                         const OocBuildParams& params, bool forceStreaming,
                         bool preserveSourceOrder)
{
    const QString& src = srcPath;   // keep the existing body's naming
    QTextStream out(stdout), err(stderr);

    if (dest.isEmpty())
        dest = QFileInfo(src).path() + "/" +
               QFileInfo(src).completeBaseName() + ".ooc";

    const bool useRust = RustImporter::shouldUse(src);
    if (!useRust && !CloudReader::canRead(src)) {
        err << "import: unsupported source format: " << src << "\n";
        return 1;
    }

    QString why;
    if (!OocCloud::validateBuildParams(params, &why)) {
        err << "import: " << why << "\n";
        return 2;
    }

    // Per-phase time and peak RSS of the whole conversion, printed at the end.
    // Started before the header probe so that cost is accounted for too; the
    // "imported … in N ms" figure below still starts after it, as it always has.
    BuildMetrics metrics;
    const auto t0 = std::chrono::steady_clock::now();
    QString e;
    bool ok = false;

    if (useRust) {
        // Same call shape as the C++ branch below: in-memory unless
        // --streaming, so the two importers can be compared mode for mode.
        RustImporter::Result res;
        ok = RustImporter::importFile(src, dest, params, preserveSourceOrder,
                forceStreaming ? RustImporter::Mode::Streaming
                               : RustImporter::Mode::InMemory,
                {}, &metrics, &res, &e);
        metrics.finish();
        const double ms = std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - t0).count();
        if (!ok) {
            err << "import: " << (e.isEmpty() ? "failed" : e) << "\n";
            return 1;
        }
        out << QString("imported %1 → %2 in %3 ms (%4 MB) "
                       "[%5, rust, internalMax=%6 leafMax=%7 maxLevel=%8]\n")
                   .arg(QFileInfo(src).fileName(), QFileInfo(dest).fileName())
                   .arg(ms, 0, 'f', 1)
                   .arg(QFileInfo(dest).size() / (1024.0 * 1024.0), 0, 'f', 1)
                   .arg(res.streaming ? "streaming" : "in-memory")
                   .arg(params.internalMax).arg(params.leafMax).arg(params.maxLevel);
        out << "\n" << metrics.report();
        return 0;
    }

    BuildMetrics::mark(&metrics, "probe source");
    const OocSourceInfo srcInfo = CloudReader::probeSource(src, preserveSourceOrder);

    if (forceStreaming) {
        // Same call shape the GUI uses for files too large to hold in RAM.
        // Reachable from here regardless of file size so the sector-based
        // path — which has its own header write and its own parameter
        // handling — can be exercised on a small fixture instead of only on
        // multi-gigabyte inputs.
        BuildMetrics::mark(&metrics, "peek bbox");
        const BboxInfo bbox = CloudReader::peekBbox(src);
        OocCloud cloud;
        cloud.setMetrics(&metrics);
        auto readerFn = [&](OocCloud::BatchCb cb, QString* rerr) {
            return CloudReader::read(src, srcInfo,
                [&](PointSet&& batch, int64_t total) {
                    cb(std::move(batch), total);
                }, rerr);
        };
        ok = cloud.buildStreaming(dest, bbox.bmin, bbox.bmax, readerFn, &e,
                                  params, srcInfo, CloudReader::pointDecoder(src, srcInfo),
                                  CloudReader::prescan(src, srcInfo));
    } else {
        ok = CloudReader::buildOoc(src, dest, &e, params, srcInfo, &metrics);
    }
    metrics.finish();

    const double ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t0).count();

    if (!ok) {
        err << "import: " << (e.isEmpty() ? "failed" : e) << "\n";
        return 1;
    }
    out << QString("imported %1 → %2 in %3 ms (%4 MB) "
                   "[%5, internalMax=%6 leafMax=%7 maxLevel=%8]\n")
               .arg(QFileInfo(src).fileName(), QFileInfo(dest).fileName())
               .arg(ms, 0, 'f', 1)
               .arg(QFileInfo(dest).size() / (1024.0 * 1024.0), 0, 'f', 1)
               .arg(forceStreaming ? "streaming, c++" : "in-memory, c++")
               .arg(params.internalMax).arg(params.leafMax).arg(params.maxLevel);
    out << "\n" << metrics.report();
    return 0;
}

// ── runMergeMode ──────────────────────────────────────────────────────────────
//
//   PointSilvaStudio --merge <out.ooc> <src1> <src2> ... [import options]
//
//   Several .las/.e57 files into one multi-source .ooc (Rust importer only):
//   one octree, every point keeping its source id, every source exportable
//   back on its own with --export --source N.
static int runMergeMode(const QStringList& srcs, const QString& dest,
                        const OocBuildParams& params, bool forceStreaming,
                        bool preserveSourceOrder)
{
    QTextStream out(stdout), err(stderr);
    if (!RustImporter::compiledIn()) {
        err << "merge: this build has no Rust importer (CMake OOC_RUST_IMPORTER)\n";
        return 1;
    }
    QString why;
    if (!OocCloud::validateBuildParams(params, &why)) {
        err << "merge: " << why << "\n";
        return 2;
    }
    BuildMetrics metrics;
    const auto t0 = std::chrono::steady_clock::now();
    RustImporter::Result res;
    QString e;
    const bool ok = RustImporter::mergeFiles(srcs, dest, params, preserveSourceOrder,
        forceStreaming ? RustImporter::Mode::Streaming : RustImporter::Mode::Auto,
        {}, &metrics, &res, &e);
    metrics.finish();
    if (!ok) {
        err << "merge: " << (e.isEmpty() ? "failed" : e) << "\n";
        return 1;
    }
    const double ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t0).count();
    out << QString("merged %1 file(s) → %2: %3 points in %4 ms (%5 MB) [%6]\n")
               .arg(srcs.size()).arg(QFileInfo(dest).fileName())
               .arg(res.points).arg(ms, 0, 'f', 1)
               .arg(QFileInfo(dest).size() / (1024.0 * 1024.0), 0, 'f', 1)
               .arg(res.streaming ? "streaming" : "in-memory");
    out << "\n" << metrics.report();
    return 0;
}

// 16 numbers (row-major 4×4) from a string or a file's text; false if not a
// rigid transformation.
static bool parseRigid(const QString& text, Rigid3d& out)
{
    return rigidFromText(text.toStdString(), out);
}

static QString matrixText(const Rigid3d& T)
{
    return QString::fromStdString(rigidToText(T));
}

// ── runRegisterMode ───────────────────────────────────────────────────────────
//
//   PointSilvaStudio --register <reference.ooc> <moving.ooc> [--pairs pairs.txt]
//                        [--init "m00 … m33" | --init-file M.txt] [--max-dist D]
//                        [--samples N] [--no-fine] [--out M.txt]
//
//   The alignment of the GUI (File → Import and align…), headless: coarse
//   from homologous point pairs (one pair per line, "rx ry rz  mx my mz" in
//   world coordinates: reference point, then the same point in the moving
//   cloud), then G-ICP. Prints the moving → reference transformation, the
//   one `--append … --transform` takes.
static int runRegisterMode(const QString& refPath, const QString& movPath, const QString& pairsPath,
                           const Rigid3d* init, double maxDist, size_t samples, bool fine,
                           const QString& outPath)
{
    QTextStream out(stdout), err(stderr);
    QString e1, e2;
    auto ref = openCloudSource(refPath, &e1);
    auto mov = openCloudSource(movPath, &e2);
    auto* refO = dynamic_cast<OocCloud*>(ref.get());
    auto* movO = dynamic_cast<OocCloud*>(mov.get());
    if (!refO || !movO) {
        err << "register: both clouds must be .ooc files " << e1 << " " << e2 << "\n";
        return 1;
    }
    Rigid3d T = init ? *init : Rigid3d{};
    double coarseRms = 0;
    if (!pairsPath.isEmpty()) {
        QFile f(pairsPath);
        if (!f.open(QIODevice::ReadOnly | QIODevice::Text)) {
            err << "register: cannot read " << pairsPath << "\n";
            return 1;
        }
        std::vector<Vec3d> src, dst;
        for (const QString& line : QString::fromUtf8(f.readAll()).split('\n')) {
            const QString l = line.section('#', 0, 0).trimmed();
            if (l.isEmpty()) continue;
            const QStringList t = l.split(QRegularExpression("[\\s,;]+"), Qt::SkipEmptyParts);
            if (t.size() != 6) { err << "register: bad pair line: " << line << "\n"; return 1; }
            dst.push_back({ t[0].toDouble(), t[1].toDouble(), t[2].toDouble() });
            src.push_back({ t[3].toDouble(), t[4].toDouble(), t[5].toDouble() });
        }
        std::vector<double> resid;
        if (!fitRigid(src, dst, T, &resid, &coarseRms)) {
            err << "register: need at least 3 non-collinear pairs\n";
            return 1;
        }
        out << QString("coarse: %1 pairs, RMS %2 m (rotation %3°, translation %4 m)\n")
                   .arg(src.size()).arg(coarseRms, 0, 'f', 4).arg(T.angleDeg(), 0, 'f', 4)
                   .arg(T.translationNorm(), 0, 'f', 3);
        for (size_t i = 0; i < resid.size(); ++i)
            out << QString("  pair %1: %2 m\n").arg(i + 1).arg(resid[i], 0, 'f', 4);
    }
    if (fine) {
        FineAlignParams fp;
        fp.maxCorrDist = maxDist;
        fp.coarseRms = coarseRms;
        if (samples > 0) { fp.refSamples = samples * 2; fp.movSamples = samples; }
        const auto t0 = std::chrono::steady_clock::now();
        const FineAlignResult r = fineAlign(*refO, refO->origin(), *movO, movO->origin(), T, fp,
            [&](int stage, int it, double rms, double fit) {
                out << QString("  G-ICP stage %1 iteration %2: RMS %3 m, overlap %4 %\n")
                           .arg(stage + 1).arg(it + 1).arg(rms, 0, 'f', 5).arg(fit * 100, 0, 'f', 1);
                out.flush();
                return true;
            });
        if (!r.ok) { err << "register: " << QString::fromStdString(r.error) << "\n"; return 1; }
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        out << QString("fine (G-ICP): %1 + %2 sample points, spacing %3 m, %4 iterations%5, "
                       "RMS %6 m within %7 m, overlap %8 %, %9 ms\n")
                   .arg(r.refPoints).arg(r.movPoints).arg(r.spacing, 0, 'f', 4).arg(r.gicp.iterations)
                   .arg(r.gicp.converged ? " (converged)" : "").arg(r.gicp.rms, 0, 'f', 5)
                   .arg(r.gicp.finalCorrDist, 0, 'f', 4).arg(r.gicp.fitness * 100, 0, 'f', 1).arg(ms, 0, 'f', 0);
        T = r.worldT;
    }
    out << "moving → reference (row-major):\n" << matrixText(T);
    if (!outPath.isEmpty()) {
        QFile f(outPath);
        if (!f.open(QIODevice::WriteOnly | QIODevice::Text)) { err << "register: cannot write " << outPath << "\n"; return 1; }
        f.write(matrixText(T).toUtf8());
    }
    return 0;
}

// ── runAppendMode ─────────────────────────────────────────────────────────────
//
//   PointSilvaStudio --append <target.ooc> <src1> [<src2> ...] [--output <out.ooc>]
//
//   Adds already-registered .las / .e57 / .ooc data to an existing .ooc,
//   inserting the points into its octree and rewriting only the nodes that
//   change (Rust importer only, rust/ooc_import/src/append.rs).
static int runAppendMode(const QString& target, const QStringList& srcs, const QString& output,
                         const Rigid3d* transform = nullptr)
{
    QTextStream out(stdout), err(stderr);
    if (!RustImporter::compiledIn()) {
        err << "append: this build has no Rust importer (CMake OOC_RUST_IMPORTER)\n";
        return 1;
    }
    const auto t0 = std::chrono::steady_clock::now();
    RustImporter::AppendResult res;
    QString e;
    std::array<double, 16> m{};
    if (transform) m = transform->toMatrix();
    if (!RustImporter::appendFiles(target, srcs, output, {}, &res, &e, {}, transform ? m.data() : nullptr)) {
        err << "append: " << (e.isEmpty() ? "failed" : e) << "\n";
        return 1;
    }
    const double ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t0).count();
    out << QString("added %1 points from %2 file(s) → %3: %4 points, %5 sources, %6 nodes "
                   "(%7 rewritten, %8 new) in %9 ms; %10 MB file, %11 MB of obsolete data removed, "
                   "%12 KB left in small gaps%13\n")
               .arg(res.pointsAdded).arg(srcs.size())
               .arg(QFileInfo(output.isEmpty() ? target : output).fileName())
               .arg(res.pointsTotal).arg(res.sourcesTotal).arg(res.nodesTotal)
               .arg(res.nodesRewritten).arg(res.nodesAdded).arg(ms, 0, 'f', 1)
               .arg(res.fileBytes / (1024.0 * 1024.0), 0, 'f', 1)
               .arg(res.obsoleteBytes / (1024.0 * 1024.0), 0, 'f', 1)
               .arg(res.deadBytes / 1024)
               .arg(res.maskCarried ? "; hidden points and labels carried over" : "");
    return 0;
}

// ── runExportMode ─────────────────────────────────────────────────────────────
//
//   The counterpart to --import, and the only way to check the claim that OOC1
//   v3 is lossless: import a file, export it, compare the two. A round trip
//   that has to be driven through a GUI is a round trip nobody runs, so it
//   lives here as well as in the File menu.
// ── runExportSourcesMode ─────────────────────────────────────────────────────
//   PointSilvaStudio --export-sources <in.ooc> [--sources all|aligned|0,2,…]
//             [--format las|laz|e57] [--frame aligned|original]
//             (--out-dir DIR | --out FILE | --combined FILE)
//             [--no-matrix] [--no-order]
//   File → Export sources… without the window (SourceExport).
static int runExportSourcesMode(const QStringList& args, int at)
{
    QTextStream out(stdout), err(stderr);
    QString in, sel = "all", format = "las", frame = "aligned", outDir, outFile, combined;
    bool matrix = true, order = true, noHidden = false;
    QString classes, original;
    for (int i = at + 1; i < args.size(); ++i) {
        const QString& a = args[i];
        auto next = [&]() { return i + 1 < args.size() ? args[++i] : QString(); };
        if      (a == "--original") original = next();
        else if (a == "--classes")  classes = next();
        else if (a == "--exclude-hidden") noHidden = true;
        else if (a == "--sources")  sel = next();
        else if (a == "--format")   format = next().toLower();
        else if (a == "--frame")    frame = next().toLower();
        else if (a == "--out-dir")  outDir = next();
        else if (a == "--out")      outFile = next();
        else if (a == "--combined") combined = next();
        else if (a == "--no-matrix") matrix = false;
        else if (a == "--no-order")  order = false;
        else if (!a.startsWith("--") && in.isEmpty()) in = a;
    }
    const int outs = !outDir.isEmpty() + !outFile.isEmpty() + !combined.isEmpty();
    if (in.isEmpty() || outs != 1 || !(format == "las" || format == "laz" || format == "e57")
        || !(frame == "aligned" || frame == "original")) {
        err << "usage: PointSilvaStudio --export-sources <in.ooc> [--sources all|aligned|0,2,...]\n"
               "                 [--format las|laz|e57] [--frame aligned|original]\n"
               "                 (--out-dir DIR | --out FILE | --combined FILE)\n"
               "                 [--original all|ID,ID,...] [--no-matrix] [--no-order]\n"
               "                 [--classes all|ID=CODE,ID=CODE,...] [--exclude-hidden]\n"
               "\n"
               "  Writes chosen sources of a cloud to LAS, LAZ or E57: one file each into\n"
               "  DIR, one source to FILE, or all of them into one FILE. --frame original\n"
               "  writes aligned sources as they were before alignment (inverse of their\n"
               "  registration, original coordinate system). Each aligned source's\n"
               "  registration matrix goes next to its file unless --no-matrix.\n"
               "  --original ids (or all) does so for those sources only. The point mask\n"
               "  (<in.ooc>.ooc1mask) adds: --classes writes labels as LAS class codes\n"
               "  (all: a suggested code each, else label ID=CODE), --exclude-hidden leaves\n"
               "  out the hidden points.\n";
        return 2;
    }
    OocCloud cloud;
    if (!cloud.load(in)) { err << "export-sources: cannot open " << in << "\n"; return 1; }
    SourceExportJob job;
    for (int id : SourceExport::sourceIds(cloud)) {
        const bool pick = sel == "all" ? SourceExport::exportable(cloud, id)
                        : sel == "aligned" ? SourceExport::registration(cloud, id).aligned
                        : sel.split(',').contains(QString::number(id));
        if (pick) job.sources.push_back(id);
    }
    if (job.sources.empty()) {
        err << "export-sources: no source matches '" << sel << "'. Sources:\n";
        for (int id : SourceExport::sourceIds(cloud))
            err << "  " << id << "  " << SourceExport::sourceName(cloud, id) << "  "
                << SourceExport::sourceFormatName(cloud, id)
                << (SourceExport::registration(cloud, id).aligned ? "  aligned" : "") << "\n";
        return 2;
    }
    job.format = format == "e57" ? SourceExportJob::Format::E57 : format == "laz" ? SourceExportJob::Format::Laz
                                                                                  : SourceExportJob::Format::Las;
    job.frame = frame == "original" ? SourceExportJob::Frame::Original : SourceExportJob::Frame::Aligned;
    if (!original.isEmpty())
        for (int id : job.sources)
            if (original == "all" || original.split(',').contains(QString::number(id)))
                job.frameOf[id] = SourceExportJob::Frame::Original;
    PointMask mask;
    if (!classes.isEmpty() || noHidden) {
        mask.init(cloud);
        if (!mask.load(in + ".ooc1mask")) { err << "export-sources: no point mask for " << in << "\n"; return 2; }
        job.mask = &mask;
        job.includeHidden = !noHidden;
        for (int l = 0; l < kMaxLabels && !classes.isEmpty(); ++l) {
            const QString name = QString::fromLatin1(mask.label(l).name);
            if (name.isEmpty()) continue;
            if (classes == "all") job.classOf[l] = std::max(0, SourceExport::suggestedClass(name) >= 0 ? SourceExport::suggestedClass(name) : 64 + l);
        }
        if (classes != "all")
            for (const QString& kv : classes.split(',', Qt::SkipEmptyParts)) {
                const QStringList p = kv.split('=');
                if (p.size() == 2) job.classOf[p[0].toInt()] = p[1].toInt();
            }
    }
    job.combined = !combined.isEmpty();
    job.outPath = !combined.isEmpty() ? combined : !outFile.isEmpty() ? outFile : outDir;
    job.outIsFile = !outFile.isEmpty();
    job.writeMatrix = matrix;
    job.preserveOrder = order;
    QStringList written;
    QString e;
    QElapsedTimer t;
    t.start();
    if (!SourceExport::run(cloud, job, &written, &e)) { err << "export-sources: " << e << "\n"; return 1; }
    for (const QString& f : written) out << "wrote " << f << " (" << QFileInfo(f).size() << " bytes)\n";
    out << "export-sources: " << job.sources.size() << " source(s) in " << t.elapsed() << " ms\n";
    return 0;
}

static int runExportMode(const QString& oocPath, QString dest,
                         bool preserveOrder, bool quiet, int sourceId)
{
    QTextStream out(stdout), err(stderr);

    OocCloud cloud;
    if (!cloud.load(oocPath)) {
        err << "export: cannot open " << oocPath << "\n";
        return 1;
    }

    if (cloud.attrSchema() == OocAttrSchema::Multi && !cloud.source(sourceId)) {
        err << "export: " << QFileInfo(oocPath).fileName() << " merges "
            << cloud.sourceCount() << " sources; pick one with --source N:\n";
        for (const auto& d : cloud.sources())
            err << "  " << d.id << "  " << d.file << "  (" << d.pointCount << " points)\n";
        return 2;
    }

    if (dest.isEmpty()) {
        // Default to the format the file (or the chosen source) came from —
        // the only choice that can be right without asking.
        const OocSourceDesc* d = cloud.source(sourceId);
        const OocSourceFormat fmt = d ? d->format : cloud.sourceFormat();
        const char* ext = "las";
        switch (fmt) {
            case OocSourceFormat::Laz: ext = "laz"; break;
            case OocSourceFormat::E57: ext = "e57"; break;
            default: break;
        }
        const QString base = d ? QFileInfo(d->file).completeBaseName()
                               : QFileInfo(oocPath).completeBaseName();
        dest = QFileInfo(oocPath).path() + "/" + base + "_export." + ext;
    }

    if (!quiet)
        out << "export: " << CloudWriter::describeExportability(cloud, sourceId) << "\n";

    ExportOptions opts;
    opts.preserveOrder = preserveOrder;
    opts.sourceId      = sourceId;

    const auto t0 = std::chrono::steady_clock::now();
    QString e;
    if (!CloudWriter::exportTo(cloud, dest, opts, &e)) {
        err << "export: " << (e.isEmpty() ? "failed" : e) << "\n";
        return 1;
    }
    const double ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t0).count();

    out << QString("exported %1 → %2 in %3 ms (%4 MB)\n")
               .arg(QFileInfo(oocPath).fileName(), QFileInfo(dest).fileName())
               .arg(ms, 0, 'f', 1)
               .arg(QFileInfo(dest).size() / (1024.0 * 1024.0), 0, 'f', 1);
    return 0;
}

// ── Settings saved under the old name ────────────────────────────────────────
//   Until the rename to PointSilva Studio the settings lived under
//   QSettings("OocViewer", "OocViewer"). Copied once into the new store, so a
//   user keeps them (e.g. the KPConv model path); the old store is left alone.
static void migrateLegacySettings()
{
    QSettings current;
    if (current.value("migratedFromOocViewer").toBool()) return;
    QSettings legacy("OocViewer", "OocViewer");
    for (const QString& key : legacy.allKeys())
        if (!current.contains(key)) current.setValue(key, legacy.value(key));
    current.setValue("migratedFromOocViewer", true);
}

// ── main ──────────────────────────────────────────────────────────────────
int main(int argc, char* argv[])
{
    // ── --version ─────────────────────────────────────────────────────────
    //   Before QApplication: it must work with no display available.
    for (int i = 1; i < argc; ++i) {
        if (qstrcmp(argv[i], "--version") != 0) continue;
        QTextStream(stdout) << "PointSilva Studio\n" << psver::fullString() << "\n"
                            << psver::copyrightLine() << "\n" << psver::licenseLine() << "\n";
        return 0;
    }

    // Il formato di superficie OpenGL va impostato come default PRIMA di
    // creare QApplication, altrimenti QVTKOpenGLNativeWidget non lo rispetta.
    QSurfaceFormat fmt = QVTKOpenGLNativeWidget::defaultFormat();
    fmt.setSamples(0);   // niente MSAA: il point cloud usa il proprio antialiasing/LOD
    QSurfaceFormat::setDefaultFormat(fmt);

    QApplication app(argc, argv);
    // Identity used by QSettings (and the macOS menu bar / window list).
    app.setOrganizationName("PointSilva");
    app.setApplicationName("PointSilva Studio");
    app.setApplicationVersion(psver::version());
    app.setDesktopFileName("pointsilva-studio");   // Linux: matches the .desktop file / icon
    {
        // Window, taskbar and Dock icon, from the sizes compiled into the binary.
        QIcon icon;
        for (int px : {16, 32, 48, 64, 128, 256, 512})
            icon.addFile(QStringLiteral(":/branding/icons/pointsilva-%1.png").arg(px));
        app.setWindowIcon(icon);
    }
    migrateLegacySettings();

    // ── --importer rust|cpp ───────────────────────────────────────────────
    //   Which implementation imports .las/.e57 (see RustImporter.h). Global so
    //   it applies to --import, to a file passed on the command line and to
    //   the File dialog alike; OOC_IMPORTER=rust|cpp does the same from the
    //   environment.
    {
        const QStringList args = app.arguments();
        const int at = args.indexOf("--importer");
        if (at >= 0) {
            const QString v = (at + 1 < args.size()) ? args[at + 1].toLower() : QString();
            if (v == "rust") {
                if (!RustImporter::compiledIn()) {
                    QTextStream(stderr) << "--importer rust: this build has no Rust importer\n";
                    return 2;
                }
                RustImporter::setPreferred(true);
            } else if (v == "cpp" || v == "c++") {
                RustImporter::setPreferred(false);
            } else {
                QTextStream(stderr) << "usage: --importer rust|cpp\n";
                return 2;
            }
        }
    }

    // ── Modalità import (headless) ────────────────────────────────────────
    {
        const QStringList args = app.arguments();
        const int at = args.indexOf("--import");
        if (at >= 0) {
            OocBuildParams params;      // defaults from OocBuildParams
            QStringList    positional;  // <source> [<out.ooc>]
            bool           badFlag = false;
            bool           streaming = false;
            bool           preserveOrder = false;

            for (int i = at + 1; i < args.size(); ++i) {
                const QString& a = args[i];
                auto nextUInt = [&](uint32_t& dst) {
                    bool okNum = false;
                    const uint32_t v = (i + 1 < args.size())
                        ? args[++i].toUInt(&okNum) : 0u;
                    if (okNum) dst = v; else badFlag = true;
                };
                if      (a == "--internal-max") nextUInt(params.internalMax);
                else if (a == "--leaf-max")     nextUInt(params.leafMax);
                else if (a == "--max-level")    nextUInt(params.maxLevel);
                else if (a == "--streaming")    streaming = true;
                else if (a == "--preserve-order") preserveOrder = true;
                else if (a == "--importer")     ++i;   // handled globally
                else if (a.startsWith("--"))    { /* not ours: ignore */ }
                else positional << a;
            }

            if (badFlag || positional.isEmpty()) {
                QTextStream(stderr)
                    << "usage: PointSilvaStudio --import <source> [<out.ooc>]\n"
                       "                 [--internal-max N] [--leaf-max N] [--max-level N]\n"
                       "                 [--streaming] [--preserve-order] [--importer rust|cpp]\n"
                       "\n"
                       "  --internal-max  points kept as the coarse sample at each internal\n"
                       "                  node (default " << params.internalMax << "). Lower values inflate the\n"
                       "                  builder's pre-allocated node table; higher ones make\n"
                       "                  the startup preload heavier.\n"
                       "  --leaf-max      point ceiling above which a node is split (default "
                       << params.leafMax << ").\n"
                       "                  Must be greater than --internal-max.\n"
                       "  --max-level     depth cap (default " << params.maxLevel << ", hard limit 24).\n"
                       "  --streaming     force the sector-based out-of-core builder, which the\n"
                       "                  GUI picks automatically for files too large for RAM.\n"
                       "  --preserve-order  store each point's index in the source file\n"
                       "                  (+8 bytes/point) so an export can reproduce the\n"
                       "                  original record order exactly. Off by default.\n"
                       "  --importer      rust (default for .las/.e57 when compiled in) or cpp,\n"
                       "                  the original C++ reader and builder. LAZ always uses\n"
                       "                  the C++ path.\n"
                       "\n"
                       "  Per-point attributes and the source file's own header/CRS metadata\n"
                       "  are always preserved when the format allows it; --preserve-order only\n"
                       "  controls whether record ORDER is reproducible as well.\n";
                return 2;
            }
            return runImportMode(positional[0],
                                 positional.size() > 1 ? positional[1] : QString(),
                                 params, streaming, preserveOrder);
        }
    }

    // ── Modalità export di sorgenti (headless) ────────────────────────────
    {
        const QStringList args = app.arguments();
        const int at = args.indexOf("--export-sources");
        if (at >= 0) return runExportSourcesMode(args, at);
    }

    // ── Dialog di export delle sorgenti, da solo ──────────────────────────
    //   PointSilvaStudio --export-sources-dialog <in.ooc> [--snapshot out.png]
    {
        const QStringList args = app.arguments();
        const int at = args.indexOf("--export-sources-dialog");
        if (at >= 0) {
            const QString in = at + 1 < args.size() ? args[at + 1] : QString();
            const int sn = args.indexOf("--snapshot");
            OocCloud cloud;
            if (in.isEmpty() || !cloud.load(in)) {
                QTextStream(stderr) << "usage: PointSilvaStudio --export-sources-dialog <in.ooc> [--snapshot out.png]\n";
                return 2;
            }
            PointMask mask;   // the cloud's labels and hidden points, as in the window
            mask.init(cloud);
            const PointMask* maskPtr = mask.load(in + ".ooc1mask") ? &mask : nullptr;
            if (sn >= 0 && sn + 1 < args.size()) {
                SourceExportDialog dlg(cloud, maskPtr);
                dlg.show();
                QApplication::processEvents();
                QThread::msleep(300);
                QApplication::processEvents();
                return dlg.grab().save(args[sn + 1]) ? 0 : 1;
            }
            QString status;
            const bool ok = SourceExportDialog::execAndRun(cloud, nullptr, &status, maskPtr);
            if (!status.isEmpty()) QTextStream(stdout) << status.trimmed() << "\n";
            return ok ? 0 : 1;
        }
    }

    // ── Modalità export (headless) ────────────────────────────────────────
    {
        const QStringList args = app.arguments();
        const int at = args.indexOf("--export");
        if (at >= 0) {
            QStringList positional;      // <in.ooc> [<out.las|.laz|.e57>]
            bool keepOrder = true;
            bool quiet     = false;
            int  sourceId  = -1;

            for (int i = at + 1; i < args.size(); ++i) {
                const QString& a = args[i];
                if      (a == "--no-order") keepOrder = false;
                else if (a == "--quiet")    quiet = true;
                else if (a == "--source" && i + 1 < args.size()) sourceId = args[++i].toInt();
                else if (a.startsWith("--")) { /* not ours: ignore */ }
                else positional << a;
            }

            if (positional.isEmpty()) {
                QTextStream(stderr)
                    << "usage: PointSilvaStudio --export <in.ooc> [<out.las|.laz|.e57>]\n"
                       "                 [--no-order] [--quiet] [--source N]\n"
                       "\n"
                       "  The output format is taken from the extension; with no output\n"
                       "  path it defaults to the format the .ooc was imported from.\n"
                       "\n"
                       "  --no-order      ignore the stored source index and write in octree\n"
                       "                  order. Faster (sequential instead of scattered\n"
                       "                  writes) and produces the same values in a different\n"
                       "                  record order.\n"
                       "  --quiet         omit the fidelity summary line.\n"
                       "  --source N      merged (multi-source) files: export source N back to\n"
                       "                  its own format; without it the sources are listed.\n";
                return 2;
            }
            return runExportMode(positional[0],
                                 positional.size() > 1 ? positional[1] : QString(),
                                 keepOrder, quiet, sourceId);
        }
    }

    // ── Modalità append (headless) ────────────────────────────────────────
    {
        const QStringList args = app.arguments();
        const int at = args.indexOf("--append");
        if (at >= 0) {
            QStringList positional;   // <target.ooc> <src1> <src2> ...
            QString     output;
            QString     transformText;
            bool        badFlag = false;
            for (int i = at + 1; i < args.size(); ++i) {
                const QString& a = args[i];
                if (a == "--output") {
                    if (i + 1 < args.size()) output = args[++i]; else badFlag = true;
                }
                else if (a == "--transform") {
                    if (i + 1 < args.size()) transformText = args[++i]; else badFlag = true;
                }
                else if (a == "--transform-file") {
                    QFile f(i + 1 < args.size() ? args[++i] : QString());
                    if (f.open(QIODevice::ReadOnly | QIODevice::Text)) transformText = QString::fromUtf8(f.readAll());
                    else badFlag = true;
                }
                else if (a.startsWith("--")) { /* not ours: ignore */ }
                else positional << a;
            }
            if (badFlag || positional.size() < 2
                || QFileInfo(positional[0]).suffix().toLower() != "ooc") {
                QTextStream(stderr)
                    << "usage: PointSilvaStudio --append <target.ooc> <src1.las|.e57|.ooc> [<src2> ...]\n"
                       "                 [--output <out.ooc>]\n"
                       "                 [--transform \"m00 ... m33\" | --transform-file M.txt]\n"
                       "\n"
                       "  Adds already-registered point clouds to an existing .ooc: their points\n"
                       "  are inserted into its octree as given (no registration, no\n"
                       "  reprojection) and only the nodes that change are rewritten. Each added\n"
                       "  file becomes a source of the (now multi-source) cloud. The target is\n"
                       "  replaced atomically, or left untouched with --output. Hidden points and\n"
                       "  labels (.ooc1mask) are carried over.\n";
                return 2;
            }
            Rigid3d T;
            if (!transformText.isEmpty() && !parseRigid(transformText, T)) {
                QTextStream(stderr) << "append: --transform needs 16 numbers forming a rigid transformation\n";
                return 2;
            }
            return runAppendMode(positional[0], positional.mid(1), output,
                                 transformText.isEmpty() ? nullptr : &T);
        }
    }

    // ── Modalità align (interattiva, senza la finestra principale) ─────────
    //   PointSilvaStudio --align <reference.ooc> <moving.ooc> [--pairs pairs.txt] [--out M.txt]
    //   Opens the alignment window on two .ooc files and prints the moving →
    //   reference matrix when it is accepted (for --append … --transform).
    {
        const QStringList args = app.arguments();
        const int at = args.indexOf("--align");
        if (at >= 0) {
            QStringList positional;
            QString pairs, outPath;
            for (int i = at + 1; i < args.size(); ++i) {
                if (args[i] == "--pairs" && i + 1 < args.size()) pairs = args[++i];
                else if (args[i] == "--out" && i + 1 < args.size()) outPath = args[++i];
                else if (!args[i].startsWith("--")) positional << args[i];
            }
            QString e1, e2;
            std::unique_ptr<ICloudSource> ref = positional.size() == 2 ? openCloudSource(positional[0], &e1) : nullptr;
            std::unique_ptr<ICloudSource> mov = positional.size() == 2 ? openCloudSource(positional[1], &e2) : nullptr;
            auto* refO = dynamic_cast<OocCloud*>(ref.get());
            auto* movO = dynamic_cast<OocCloud*>(mov.get());
            if (!refO || !movO) {
                QTextStream(stderr) << "usage: PointSilvaStudio --align <reference.ooc> <moving.ooc> [--pairs pairs.txt] [--out M.txt]\n"
                                    << e1 << " " << e2 << "\n";
                return 2;
            }
            double mo[3];
            std::copy_n(movO->origin(), 3, mo);
            AlignDialog dlg(ref.get(), refO->origin(), QFileInfo(positional[0]).fileName(),
                            std::move(mov), mo, QFileInfo(positional[1]).fileName());
            if (!pairs.isEmpty()) {
                QString e;
                if (!dlg.loadPairs(pairs, &e)) { QTextStream(stderr) << "align: " << e << "\n"; return 1; }
            }
            if (dlg.exec() != QDialog::Accepted) return 1;
            const QString mt = matrixText(dlg.transform());
            QTextStream(stdout) << dlg.summary() << "\nmoving → reference (row-major):\n" << mt;
            if (!outPath.isEmpty()) {
                QFile f(outPath);
                if (f.open(QIODevice::WriteOnly | QIODevice::Text)) f.write(mt.toUtf8());
            }
            return 0;
        }
    }

    // ── Modalità register (headless) ──────────────────────────────────────
    {
        const QStringList args = app.arguments();
        const int at = args.indexOf("--register");
        if (at >= 0) {
            QStringList positional;
            QString pairs, outPath, initText;
            double  maxDist = 0;
            size_t  samples = 0;
            bool    fine = true, bad = false;
            for (int i = at + 1; i < args.size(); ++i) {
                const QString& a = args[i];
                auto next = [&]() -> QString { if (i + 1 < args.size()) return args[++i]; bad = true; return {}; };
                if      (a == "--pairs")     pairs = next();
                else if (a == "--out")       outPath = next();
                else if (a == "--init")      initText = next();
                else if (a == "--init-file") {
                    QFile f(next());
                    if (f.open(QIODevice::ReadOnly | QIODevice::Text)) initText = QString::fromUtf8(f.readAll()); else bad = true;
                }
                else if (a == "--max-dist")  maxDist = next().toDouble();
                else if (a == "--samples")   samples = next().toULongLong();
                else if (a == "--no-fine")   fine = false;
                else if (a.startsWith("--")) { /* not ours */ }
                else positional << a;
            }
            Rigid3d init;
            if (!initText.isEmpty() && !parseRigid(initText, init)) bad = true;
            if (bad || positional.size() != 2) {
                QTextStream(stderr)
                    << "usage: PointSilvaStudio --register <reference.ooc> <moving.ooc> [--pairs pairs.txt]\n"
                       "                 [--init \"m00 ... m33\" | --init-file M.txt] [--max-dist D]\n"
                       "                 [--samples N] [--no-fine] [--out M.txt]\n"
                       "\n"
                       "  Rigid alignment of the moving cloud onto the reference: coarse from\n"
                       "  homologous point pairs (lines \"rx ry rz  mx my mz\", world coordinates),\n"
                       "  then fine with Generalized-ICP. Prints the moving -> reference matrix\n"
                       "  that --append ... --transform takes.\n";
                return 2;
            }
            return runRegisterMode(positional[0], positional[1], pairs, initText.isEmpty() ? nullptr : &init,
                                   maxDist, samples, fine, outPath);
        }
    }

    // ── Modalità merge (headless) ─────────────────────────────────────────
    {
        const QStringList args = app.arguments();
        const int at = args.indexOf("--merge");
        if (at >= 0) {
            OocBuildParams params;
            QStringList    positional;  // <out.ooc> <src1> <src2> ...
            bool           badFlag = false, streaming = false, preserveOrder = false;
            for (int i = at + 1; i < args.size(); ++i) {
                const QString& a = args[i];
                auto nextUInt = [&](uint32_t& dst) {
                    bool okNum = false;
                    const uint32_t v = (i + 1 < args.size()) ? args[++i].toUInt(&okNum) : 0u;
                    if (okNum) dst = v; else badFlag = true;
                };
                if      (a == "--internal-max")   nextUInt(params.internalMax);
                else if (a == "--leaf-max")       nextUInt(params.leafMax);
                else if (a == "--max-level")      nextUInt(params.maxLevel);
                else if (a == "--streaming")      streaming = true;
                else if (a == "--preserve-order") preserveOrder = true;
                else if (a.startsWith("--"))      { /* not ours: ignore */ }
                else positional << a;
            }
            if (badFlag || positional.size() < 2
                || QFileInfo(positional[0]).suffix().toLower() != "ooc") {
                QTextStream(stderr)
                    << "usage: PointSilvaStudio --merge <out.ooc> <src1.las|.e57|.ooc> [<src2> ...]\n"
                       "                 [--internal-max N] [--leaf-max N] [--max-level N]\n"
                       "                 [--streaming] [--preserve-order]\n"
                       "\n"
                       "  Merges LAS/E57 files or OOC files into one rebuilt octree whose points\n"
                       "  remember which source file they came from. OOC cannot be mixed with\n"
                       "  LAS/E57 in the same merge. OOC masks and labels follow their points.\n"
                       "  View → Color by → Source file; --export --source N\n"
                       "  writes one source back). The sources must share a coordinate system:\n"
                       "  they are merged as given, without reprojection.\n";
                return 2;
            }
            return runMergeMode(positional.mid(1), positional[0], params, streaming, preserveOrder);
        }
    }

    // ── Modalità benchmark (headless) ─────────────────────────────────────
    // Intercettata prima di qualunque UI: misura i backend di storage sugli
    // stessi file e stampa il report, senza aprire finestre.
    {
        const QStringList args = app.arguments();
        const int benchAt = args.indexOf("--bench");
        if (benchAt >= 0) {
            BenchOptions opt;
            QStringList  files;
            bool         csv = false;

            for (int i = benchAt + 1; i < args.size(); ++i) {
                const QString& a = args[i];
                auto next = [&]() -> QString {
                    return (i + 1 < args.size()) ? args[++i] : QString();
                };
                if      (a == "--csv")     csv = true;
                else if (a == "--repeat")  opt.repeats     = std::max(1, next().toInt());
                else if (a == "--threads") opt.threads     = std::max(1, next().toInt());
                else if (a == "--budget")  opt.pointBudget = next().toLongLong();
                else if (a == "--first-frame") opt.firstFramePoints = next().toLongLong();
                else if (a == "--first-frame-warm")
                    opt.firstFrameWarmRepeats = std::max(1, next().toInt());
                else if (a == "--first-frame-threads")
                    opt.firstFrameThreads = std::max(1, next().toInt());
                else if (a == "--first-frame-level")
                    opt.firstFrameMaxLevel = std::max(0, next().toInt());
                else if (a == "--file-order") opt.order = BenchOptions::Order::FileOrder;
                else if (a == "--priority-order") opt.order = BenchOptions::Order::Priority;
                else if (a == "--priority-spacing")
                    opt.prioritySpacingPx = std::max(0.1f, next().toFloat());
                else if (a == "--random-hint") opt.madviseRandom = true;
                else if (a == "--no-prefetch") opt.prefetch = false;
                else if (a == "--sector-prefetch") {
                    opt.prefetchMode = BenchOptions::Prefetch::Sector;
                    // Optional trailing byte count; if the next token doesn't
                    // parse as one, put it back (it's the next flag/file).
                    if (i + 1 < args.size()) {
                        bool ok = false;
                        const qint64 mb = args[i + 1].toLongLong(&ok);
                        if (ok && mb > 0) { opt.sectorBlockBytes = mb; ++i; }
                    }
                }
                else if (a.startsWith("--")) { /* ignora flag sconosciuti */ }
                else files << a;
            }

            if (files.isEmpty()) {
                QTextStream(stderr)
                    << "usage: PointSilvaStudio --bench <file> [<file2>] "
                       "[--repeat N] [--threads N] [--budget N|0] [--first-frame N]\n"
                       "                 [--first-frame-warm N] [--first-frame-level N]\n"
                       "                 [--first-frame-threads N]\n"
                       "                 [--file-order] [--priority-order] "
                       "[--priority-spacing PX]\n"
                       "                 [--random-hint] [--no-prefetch] "
                       "[--sector-prefetch [BYTES]] [--csv]\n"
                       "  defaults reproduce the viewer: readers = its thread pool size,\n"
                       "  read-ahead on; --threads N / --no-prefetch exist for A/B runs.\n"
                       "  --priority-order replays LodManager::selectCut against a synthetic\n"
                       "  camera instead of plain BFS; --sector-prefetch batches node prefetch\n"
                       "  into merged madvise ranges (default 8 MB blocks) instead of per-node.\n";
                return 2;
            }
            // --budget 0 = no ceiling: traverse the whole cloud. That is what
            // a content check needs, since a truncated descent lands on a
            // different subset in each backend.
            if (opt.pointBudget <= 0)
                opt.pointBudget = std::numeric_limits<int64_t>::max();
            return runBenchMode(files, opt, csv);
        }
    }

    // oocPath è l'obiettivo di tutto il blocco che segue: alla fine deve
    // contenere il percorso di un file apribile direttamente (un .ooc oppure
    // un COPC/LAZ, che porta con sé la propria gerarchia).
    QString oocPath;

    // The file to open: the first argument that is neither a flag nor the
    // value of --importer.
    QString arg;
    {
        const QStringList args = app.arguments();
        for (int i = 1; i < args.size(); ++i) {
            if (args[i] == "--importer") { ++i; continue; }
            if (args[i].startsWith("--")) continue;
            arg = args[i];
            break;
        }
    }

    // ── Splash ────────────────────────────────────────────────────────────
    //   Solo da qui in poi: tutte le modalità headless sono già uscite.
    //   --no-splash la disattiva; i selftest la saltano da soli.
    std::unique_ptr<SplashScreen> splash;
    if (!app.arguments().contains("--no-splash")
        && !qEnvironmentVariableIsSet("OOC_OPTIMIZE_SELFTEST")) {
#ifdef __APPLE__
        macBringAppToFront();   // altrimenti, da terminale, resta dietro alle altre finestre
#endif
        splash = std::make_unique<SplashScreen>();
        splash->present();
    }
    // Da chiamare prima di aprire un dialogo: la splash è sempre in primo
    // piano e lo coprirebbe.
    auto leaveSplash = [&] {
        if (!splash) return;
        splash->waitMinimum();
        splash->hide();
        QApplication::processEvents();   // via dallo schermo prima che il dialogo si apra
    };

    if (!arg.isEmpty()) {
        // ── Percorso passato da riga di comando ──────────────────────────
        if (isDirectlyViewable(arg)) {
            // Già indicizzato (.ooc) o COPC: nessun import necessario.
            oocPath = arg;
        } else if (CloudReader::canRead(arg) || RustImporter::handles(arg)) {
            // Formato sorgente supportato (LAS/E57/LAZ): lo importa mostrando
            // il dialog di progresso e ottiene il .ooc risultante.
            leaveSplash();
            oocPath = importWithProgress(arg, nullptr, false);
        } else {
            // Estensione non riconosciuta (o supporto non compilato, es. E57
            // senza HAVE_E57): avvisa e termina.
            leaveSplash();
            QMessageBox::critical(nullptr, "Unsupported format",
                "Supported: .ooc  .las"
#ifdef HAVE_COPC
                "  .laz (COPC, opened in place)"
#endif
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
            "Point clouds (*.ooc *.las *.laz"
#if defined(HAVE_E57) || defined(HAVE_RUST_IMPORTER)
            " *.e57"
#endif
            ");;"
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
            ";;Synthetic demo (open to generate)";

        // Dialog nativo. A questo punto l'app non ha ancora nessuna finestra
        // e, lanciata da terminale (es. quello di VS Code), parte come
        // processo in background: il pannello nativo poteva non comparire
        // mai. Per questo qui si usava il dialog di Qt, che però interroga il
        // disco in modo sincrono e su cartelle cloud lente (OneDrive in
        // sincronizzazione) andava in crash dentro Qt aprendo la tendina
        // "Look in". Portare prima l'app in primo piano risolve il primo
        // problema e permette di usare il pannello di sistema, che gestisce
        // le cartelle cloud.
#ifdef __APPLE__
        macBringAppToFront();
#endif
        // Più file selezionati insieme (.las/.e57) = unione in un unico
        // .ooc multi-sorgente, con gli stessi dialog della GUI.
        leaveSplash();
        const QStringList picked = QFileDialog::getOpenFileNames(
            nullptr, "Open point cloud (select several .las/.e57 or .ooc files to merge)", {}, filter);
        const QString chosen = picked.isEmpty() ? QString() : picked.first();

        if (picked.size() > 1) {
            oocPath = mergeCloudsWithDialogs(nullptr, picked);
        } else if (chosen.isEmpty()) {
            // Utente ha annullato il dialog: invece di uscire, genera (se non
            // già presente) e apre una nuvola sintetica dimostrativa.
            // Nella cartella dati dell'utente: aperta dal Finder, l'app ha
            // "/" come cartella corrente, dove non si può scrivere.
            const QString dataDir =
                QStandardPaths::writableLocation(QStandardPaths::AppDataLocation);
            QDir().mkpath(dataDir);
            oocPath = QDir(dataDir).filePath("demo.ooc");
            if (!QFileInfo::exists(oocPath)) {
                if (splash) {
                    splash->setProgress(-1, "Generating the demo cloud…");
                    splash->present();
                }
                generateDemo(oocPath);
            }
        } else {
            // File scelto: se è già apribile così com'è (.ooc oppure COPC, che
            // ha la propria gerarchia a bordo) lo si usa direttamente,
            // altrimenti va importato (lettura sorgente + costruzione octree).
            oocPath = isDirectlyViewable(chosen)
                        ? chosen
                        : importWithProgress(chosen, nullptr, false);
        }
    }

    // oocPath vuoto significa import fallito o annullato: non c'è nulla da
    // mostrare, quindi si esce con codice di errore.
    if (oocPath.isEmpty()) return 1;

    // A questo punto sul disco esiste un .ooc valido, ma la nuvola di punti
    // NON è ancora stata caricata in memoria: il caricamento vero e proprio
    // (mmap dell'indice + dei nodi) avviene dentro il costruttore di
    // MainWindow, che chiama OocCloud::load(oocPath) (vedi MainWindow.cpp).
    if (splash) {
        // Nessuna percentuale: l'apertura non ne fornisce una reale.
        splash->setProgress(-1, "Opening " + QFileInfo(oocPath).fileName() + "…");
        splash->present();
    }
    MainWindow win(oocPath);
    win.resize(1280, 800);
    if (splash) splash->waitMinimum();
    win.show();
    if (splash) {
        splash->finish(&win);
        splash.reset();
    }
    // Test aid (see MainWindow::onOptimizeFile): run the optimization alone.
    if (qEnvironmentVariableIsSet("OOC_OPTIMIZE_SELFTEST"))
        QTimer::singleShot(1500, &win, [&win] { QMetaObject::invokeMethod(&win, "onOptimizeFile"); QTimer::singleShot(500, qApp, &QApplication::quit); });
    return app.exec();
}
