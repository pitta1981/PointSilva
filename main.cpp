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
    // Place the .ooc next to the source file
    QString oocPath = QFileInfo(srcPath).path() + "/" +
                      QFileInfo(srcPath).completeBaseName() + ".ooc";

    if (QFileInfo::exists(oocPath)) {
        auto btn = QMessageBox::question(parent, "Re-import?",
            QString("%1 already exists. Use it?\n(No = re-read source file)")
                .arg(QFileInfo(oocPath).fileName()));
        if (btn == QMessageBox::Yes) return oocPath;
    }

    // Peek at the file header to decide read strategy.
    BboxInfo bbox = CloudReader::peekBbox(srcPath);

    // Use sector-based streaming when estimated RAM > ~1.5 GB.
    // For a 1.28B-point LAS: 1.28B × 16 B = 20.5 GB → streaming.
    // Peak streaming RAM ≈ largest_sector × 16 B (typically total/8).
    constexpr int64_t STREAM_THRESHOLD_BYTES = 1'500'000'000LL;
    bool useStreaming = bbox.valid
        && bbox.estimatedPoints * static_cast<int64_t>(sizeof(Point3f))
           > STREAM_THRESHOLD_BYTES;

    QProgressDialog dlg(
        "Reading " + QFileInfo(srcPath).fileName() + "…",
        "Cancel", 0, 100, parent);
    dlg.setWindowModality(Qt::ApplicationModal);
    dlg.setMinimumDuration(0);
    dlg.show();
    QApplication::processEvents();

    std::atomic<int64_t> readPts{0}, totalPts{1};
    std::atomic<bool>    inBuildPhase{false};
    QString err; bool ok = false;

    QFuture<void> fut = QtConcurrent::run([&] {
        OocCloud tmpCloud;

        if (useStreaming) {
            auto readerFn = [&](OocCloud::BatchCb cb, QString* e) {
                return CloudReader::read(srcPath,
                    [&](std::vector<Point3f>&& batch, int64_t total) {
                        if (total > 0) totalPts.store(total);
                        readPts.fetch_add(static_cast<int64_t>(batch.size()));
                        cb(std::move(batch), total);
                    }, e);
            };
            ok = tmpCloud.buildStreaming(oocPath, bbox.bmin, bbox.bmax,
                                        readerFn, &err);
        } else {
            std::vector<Point3f> allPts;
            if (bbox.estimatedPoints > 0)
                allPts.reserve(static_cast<size_t>(bbox.estimatedPoints));

            ok = CloudReader::read(srcPath,
                [&](std::vector<Point3f>&& batch, int64_t total) {
                    if (total > 0) totalPts.store(total);
                    readPts.fetch_add(static_cast<int64_t>(batch.size()));
                    allPts.insert(allPts.end(),
                                  std::make_move_iterator(batch.begin()),
                                  std::make_move_iterator(batch.end()));
                }, &err);

            if (ok && !allPts.empty()) {
                inBuildPhase.store(true);
                ok = tmpCloud.build(oocPath, std::move(allPts));
                if (!ok) err = "OocCloud::build() failed";
            }
        }
    });

    while (fut.isRunning()) {
        QApplication::processEvents(QEventLoop::AllEvents, 30);
        if (dlg.wasCanceled()) { fut.waitForFinished(); return {}; }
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
        QMessageBox::critical(parent, "Import error",
            err.isEmpty() ? "Unknown error" : err);
        return {};
    }

    dlg.setValue(100);
    return oocPath;
}

// ── main ──────────────────────────────────────────────────────────────────
int main(int argc, char* argv[])
{
    // Required before QApplication for QVTKOpenGLNativeWidget
    QSurfaceFormat fmt = QVTKOpenGLNativeWidget::defaultFormat();
    fmt.setSamples(0);
    QSurfaceFormat::setDefaultFormat(fmt);

    QApplication app(argc, argv);
    app.setApplicationName("OocViewer");

    QString oocPath;

    if (argc > 1) {
        // ── Path supplied on command line ────────────────────────────────
        QString arg = argv[1];
        if (QFileInfo(arg).suffix().toLower() == "ooc") {
            oocPath = arg;
        } else if (CloudReader::canRead(arg)) {
            oocPath = importWithProgress(arg, nullptr);
        } else {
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
        // ── Interactive open dialog ──────────────────────────────────────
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
            // Cancelled → run the synthetic demo
            oocPath = "demo.ooc";
            if (!QFileInfo::exists(oocPath)) generateDemo(oocPath);
        } else {
            QString ext = QFileInfo(chosen).suffix().toLower();
            oocPath = (ext == "ooc") ? chosen : importWithProgress(chosen, nullptr);
        }
    }

    if (oocPath.isEmpty()) return 1;

    MainWindow win(oocPath);
    win.resize(1280, 800);
    win.show();
    return app.exec();
}
