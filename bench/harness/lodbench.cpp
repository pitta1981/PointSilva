// Headless LOD benchmark: drives LodManager against an offscreen render window
// and times the LOD re-evaluation + rebuild, and the render that follows, with
// and without a PointMask. Also hashes the geometry handed to VTK so two builds
// of the viewer can be compared for identical output.
//
//   lodbench <cloud> [--budget N] [--iters K] [--zoom F] [--size WxH]
#include "ICloudSource.h"
#include "LodManager.h"
#include "PointMask.h"
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QStringList>
#include <QThreadPool>
#include "DensityMap.h"
#include "AttrColoring.h"
#include <vtkActor.h>
#include <vtkActorCollection.h>
#include <vtkCamera.h>
#include <vtkCellArray.h>
#include <vtkDataArray.h>
#include <vtkMapper.h>
#include <vtkNew.h>
#include <vtkPointData.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkPolyDataMapper.h>
#include <vtkRenderWindow.h>
#include <vtkRenderer.h>
#include <vtkUnsignedCharArray.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

static uint64_t fnv(const void* p, size_t n, uint64_t h = 1469598103934665603ull)
{
    const unsigned char* b = static_cast<const unsigned char*>(p);
    for (size_t i = 0; i < n; ++i) { h ^= b[i]; h *= 1099511628211ull; }
    return h;
}

struct Geo { long long n = 0; uint64_t hc = 0, hk = 0; long long cells = 0; };
static Geo geometry(vtkRenderer* ren)
{
    Geo g;
    vtkActorCollection* ac = ren->GetActors();
    ac->InitTraversal();
    vtkActor* a = ac->GetNextActor();
    if (!a) return g;
    auto* pd = vtkPolyData::SafeDownCast(a->GetMapper()->GetInput());
    if (!pd || !pd->GetPoints()) return g;
    g.n = pd->GetNumberOfPoints();
    vtkDataArray* c = pd->GetPoints()->GetData();
    g.hc = fnv(c->GetVoidPointer(0), static_cast<size_t>(g.n) * 3 * sizeof(float));
    if (auto* k = vtkUnsignedCharArray::SafeDownCast(pd->GetPointData()->GetScalars())) {
        // RGB only, so builds that hand VTK RGB and RGBA compare equal.
        const int nc = k->GetNumberOfComponents();
        const unsigned char* q = k->GetPointer(0);
        uint64_t h = 1469598103934665603ull;
        for (long long i = 0; i < g.n; ++i) h = fnv(q + i * nc, 3, h);
        g.hk = h;
    }
    g.cells = pd->GetVerts() ? pd->GetVerts()->GetNumberOfConnectivityIds() : 0;
    return g;
}

static double median(std::vector<double> v)
{
    if (v.empty()) return 0;
    std::sort(v.begin(), v.end());
    return v[v.size() / 2];
}

int main(int argc, char** argv)
{
    QCoreApplication app(argc, argv);
    const QStringList args = app.arguments();
    if (args.size() < 2) { std::fprintf(stderr, "usage: lodbench <cloud> [--budget N] [--iters K] [--zoom F]\n"); return 2; }
    long long budget = 20'000'000; int iters = 9; double zoom = 1.0; int W = 1920, H = 1080; double spacing = 0; QString dump, color;
    for (int i = 2; i < args.size(); ++i) {
        if (args[i] == "--budget") budget = args[++i].toLongLong();
        else if (args[i] == "--iters") iters = args[++i].toInt();
        else if (args[i] == "--zoom") zoom = args[++i].toDouble();
        else if (args[i] == "--spacing") spacing = args[++i].toDouble();
        else if (args[i] == "--dump") dump = args[++i];
        else if (args[i] == "--color") color = args[++i];
        else if (args[i] == "--size") { const auto p = args[++i].split('x'); W = p[0].toInt(); H = p[1].toInt(); }
    }

    QString err;
    auto cloud = openCloudSource(args[1], &err);
    if (!cloud) { std::fprintf(stderr, "open failed: %s\n", qUtf8Printable(err)); return 1; }

    vtkNew<vtkRenderer> ren;
    vtkNew<vtkRenderWindow> win;
    win->SetOffScreenRendering(1);
    win->AddRenderer(ren);
    win->SetSize(W, H);

    // Same framing as MainWindow::fitCamera, optionally dollied in.
    const float* b0 = cloud->globalBmin(); const float* b1 = cloud->globalBmax();
    const double cx = (b0[0]+b1[0])*.5, cy = (b0[1]+b1[1])*.5, cz = (b0[2]+b1[2])*.5;
    const double dx = b1[0]-b0[0], dy = b1[1]-b0[1], dz = b1[2]-b0[2];
    const double diag = std::sqrt(dx*dx + dy*dy + dz*dz);
    auto* cam = ren->GetActiveCamera();
    cam->SetFocalPoint(cx, cy, cz);
    cam->SetPosition(cx, cy - diag * 1.5 / zoom, cz + diag * 0.4 / zoom);
    cam->SetViewUp(0, 0, 1);

    LodManager lod(cloud.get(), ren);
    lod.setStillBudget(budget);
    if (spacing > 0) lod.setTargetSpacingPx(static_cast<float>(spacing));
    win->Render();
    {
        // The call that queues the first wave of node loads: how long does the
        // caller (the UI thread, in the viewer) stay inside it?
        QElapsedTimer t; t.start();
        lod.updateScene();
        std::printf("first updateScene (queues the load wave): %.1f ms\n", t.nsecsElapsed() / 1e6);
    }

    // Let the still view load completely: keep refreshing until the drawn
    // point count has been stable for a while.
    auto settle = [&] {
        QElapsedTimer total, stable; total.start(); stable.start();
        int last = -1;
        while (total.elapsed() < 120000) {
            QCoreApplication::processEvents(QEventLoop::AllEvents, 20);
            lod.updateScene();
            if (lod.visiblePoints() != last) { last = lod.visiblePoints(); stable.restart(); }
            else if (stable.elapsed() > 600) break;
        }
        win->Render();
    };
    settle();

    std::printf("cloud=%s  points=%llu  nodes=%d  still budget=%lld  interact budget=%lld  viewport=%dx%d\n",
                qUtf8Printable(args[1]), static_cast<unsigned long long>(cloud->totalPoints()),
                cloud->nodeCount(), static_cast<long long>(lod.stillBudget()),
                static_cast<long long>(lod.interactBudget()), W, H);

    DensityMap dens;
    if (color == "elev") lod.setColorMode(LodManager::ColorMode::Elevation);
    else if (color == "density") {
        dens.compute(*cloud);
        lod.setColorMode(LodManager::ColorMode::Density, &dens);
        // per-point densities are computed in the background: wait for them
        QElapsedTimer w; w.start();
        while (w.elapsed() < 4000) QCoreApplication::processEvents(QEventLoop::AllEvents, 50);
        QThreadPool::globalInstance()->waitForDone();
        QCoreApplication::processEvents();
    }
    else if (color.startsWith("attr:"))
        lod.setAttributeColorMode(static_cast<AttrField>(color.mid(5).toInt()));
    if (!color.isEmpty()) std::printf("colour mode: %s\n", qUtf8Printable(color));

    PointMask mask;
    mask.init(*cloud);

    auto run = [&](const char* name, bool interact) {
        std::vector<double> tu, tr;
        Geo g;
        for (int k = 0; k < iters + 1; ++k) {
            lod.setInteracting(!interact);        // resets the drag throttle …
            lod.setInteracting(interact);         // … and forces a re-evaluation
            lod.maskChanged();
            QElapsedTimer t; t.start();
            lod.updateScene();
            const double u = t.nsecsElapsed() / 1e6;
            t.restart();
            win->Render();
            const double r = t.nsecsElapsed() / 1e6;
            if (k > 0) { tu.push_back(u); tr.push_back(r); }   // first one is warm-up
            g = geometry(ren);
        }
        // Framebuffer of the last render: hashed, and optionally written out.
        uint64_t hpix = 0;
        {
            unsigned char* px = win->GetPixelData(0, 0, W - 1, H - 1, 0);
            if (px) {
                hpix = fnv(px, static_cast<size_t>(W) * H * 3);
                if (!dump.isEmpty()) {
                    QString fn = dump + "_" + QString(name).remove(' ').replace('/', '-') + ".ppm";
                    if (FILE* f = std::fopen(qUtf8Printable(fn), "wb")) {
                        std::fprintf(f, "P6\n%d %d\n255\n", W, H);
                        for (int y = H - 1; y >= 0; --y)
                            std::fwrite(px + static_cast<size_t>(y) * W * 3, 1, static_cast<size_t>(W) * 3, f);
                        std::fclose(f);
                    }
                }
                delete[] px;
            }
        }
        std::printf("pixels=%016llx  ", static_cast<unsigned long long>(hpix));
        std::printf("%-26s nodes=%-5d drawn=%-9lld update+rebuild=%8.2f ms  render=%8.2f ms  hash=%016llx/%016llx\n",
                    name, lod.visibleNodes(), g.n, median(tu), median(tr),
                    static_cast<unsigned long long>(g.hc), static_cast<unsigned long long>(g.hk));
        std::fflush(stdout);
    };

    run("still    / no mask", false);
    run("interact / no mask", true);

    // Label every third point of every node (no point hidden).
    {
        std::strncpy(mask.label(3).name, "bench", sizeof(mask.label(3).name) - 1);
        mask.label(3).r = 250; mask.label(3).g = 10; mask.label(3).b = 200;
        SelectionResult sel;
        for (int n = 0; n < cloud->nodeCount(); ++n) {
            const uint32_t c = cloud->node(n).pointCount;
            if (!c) continue;
            auto& v = sel.byNode[n];
            for (uint32_t i = 0; i < c; i += 3) v.push_back(i);
            sel.totalSelected += v.size();
        }
        mask.applyFlags(sel, makeLabel(3));
        lod.setPointMask(&mask);
    }
    run("still    / labelled", false);
    run("interact / labelled", true);

    // Additionally hide every seventh point of every node.
    {
        SelectionResult sel;
        for (int n = 0; n < cloud->nodeCount(); ++n) {
            const uint32_t c = cloud->node(n).pointCount;
            if (!c) continue;
            auto& v = sel.byNode[n];
            for (uint32_t i = 0; i < c; i += 7) v.push_back(i);
            sel.totalSelected += v.size();
        }
        mask.applyFlags(sel, kFlagHidden);
    }
    run("still    / label+hidden", false);
    run("interact / label+hidden", true);

    lod.setPointMask(nullptr);
    return 0;
}
