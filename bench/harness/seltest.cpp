// Runs the selection tools headless and prints, for each query, the size and a
// hash of the result plus the wall time — so two builds can be compared for
// identical selections.
#include "ICloudSource.h"
#include "LassoSelector.h"
#include "PlaneSelector.h"
#include "NoiseFilter.h"
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QEventLoop>
#include <vtkCamera.h>
#include <vtkNew.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

static uint64_t fnv(const void* p, size_t n, uint64_t h)
{
    const unsigned char* b = static_cast<const unsigned char*>(p);
    for (size_t i = 0; i < n; ++i) { h ^= b[i]; h *= 1099511628211ull; }
    return h;
}
static void report(const char* name, const SelectionResult& r, double ms)
{
    std::vector<int> nodes;
    uint64_t total = 0;
    for (auto& [n, v] : r.byNode) if (!v.empty()) { nodes.push_back(n); total += v.size(); }
    std::sort(nodes.begin(), nodes.end());
    uint64_t h = 1469598103934665603ull;
    bool sorted = true;
    for (int n : nodes) {
        const auto& v = r.byNode.at(n);
        sorted = sorted && std::is_sorted(v.begin(), v.end());
        h = fnv(&n, sizeof n, h);
        h = fnv(v.data(), v.size() * sizeof(uint32_t), h);
    }
    std::printf("%-30s pts=%-10llu (reported %llu) nodes=%-6zu sorted=%d hash=%016llx  %9.1f ms\n",
                name, (unsigned long long)total, (unsigned long long)r.totalSelected,
                nodes.size(), sorted ? 1 : 0, (unsigned long long)h, ms);
    std::fflush(stdout);
}

int main(int argc, char** argv)
{
    QCoreApplication app(argc, argv);
    if (argc < 2) return 2;
    double zoom = argc > 2 ? atof(argv[2]) : 1.0;
    QString err;
    auto cloud = openCloudSource(argv[1], &err);
    if (!cloud) { std::fprintf(stderr, "open failed\n"); return 1; }
    const int W = 1920, H = 1080;

    const float* b0 = cloud->globalBmin(); const float* b1 = cloud->globalBmax();
    const double cx = (b0[0]+b1[0])*.5, cy = (b0[1]+b1[1])*.5, cz = (b0[2]+b1[2])*.5;
    const double dx = b1[0]-b0[0], dy = b1[1]-b0[1], dz = b1[2]-b0[2];
    const double diag = std::sqrt(dx*dx + dy*dy + dz*dz);
    vtkNew<vtkCamera> cam;
    cam->SetFocalPoint(cx, cy, cz);
    cam->SetPosition(cx, cy - diag * 1.5 / zoom, cz + diag * 0.4 / zoom);
    cam->SetViewUp(0, 0, 1);
    cam->SetClippingRange(diag * 1e-3, diag * 10);

    using Poly = std::vector<std::array<int,2>>;
    std::vector<std::pair<const char*, Poly>> polys;
    polys.push_back({"lasso rect (axis-aligned)", {{500,300},{1400,300},{1400,800},{500,800}}});
    polys.push_back({"lasso triangle", {{960,100},{1700,950},{200,900}}});
    { Poly star; for (int i = 0; i < 10; ++i) { double a = i * M_PI / 5, r = (i & 1) ? 180 : 480;
        star.push_back({int(960 + r * std::cos(a)), int(540 + r * std::sin(a))}); }
      polys.push_back({"lasso star (concave)", star}); }
    { Poly free; std::mt19937 rng(7); std::uniform_real_distribution<double> j(-9, 9);
      for (int i = 0; i < 420; ++i) { double a = i * 2 * M_PI / 420, r = 330 + 60 * std::sin(7 * a);
        free.push_back({int(900 + r * 1.5 * std::cos(a) + j(rng)), int(520 + r * std::sin(a) + j(rng))}); }
      polys.push_back({"lasso freehand 420 vtx", free}); }
    polys.push_back({"lasso bow-tie (self-x)", {{400,300},{1500,800},{1500,300},{400,800}}});
    polys.push_back({"lasso sliver", {{300,500},{1600,506},{1600,509},{300,503}}});
    polys.push_back({"lasso whole screen", {{-50,-50},{2000,-50},{2000,1200},{-50,1200}}});
    polys.push_back({"lasso tiny", {{960,540},{968,541},{965,549}}});
    polys.push_back({"lasso off-screen part", {{1500,700},{2300,650},{2200,1300},{1400,1150}}});

    LassoSelector lasso(cloud.get());
    for (auto& [name, poly] : polys) {
        QEventLoop loop; SelectionResult res; QElapsedTimer t;
        auto c = QObject::connect(&lasso, &LassoSelector::selectionComplete,
                                  [&](SelectionResult r) { res = std::move(r); loop.quit(); });
        t.start();
        lasso.startSelection(poly, cam, W, H);
        loop.exec();
        report(name, res, t.nsecsElapsed() / 1e6);
        QObject::disconnect(c);
    }

    // Surface selection seeded on points of the cloud itself.
    PlaneSelector plane(cloud.get());
    std::vector<Point3f> root;
    cloud->loadNodeData(0, root);
    for (size_t pick : { size_t(0), root.size() / 3, root.size() / 2, root.size() - 1 }) {
        if (root.empty()) break;
        const Point3f p = root[std::min(pick, root.size() - 1)];
        for (float gap : { 0.3f, 2.0f }) {
            QEventLoop loop; SelectionResult res; QElapsedTimer t;
            auto c = QObject::connect(&plane, &PlaneSelector::selectionComplete,
                                      [&](SelectionResult r) { res = std::move(r); loop.quit(); });
            t.start();
            plane.startSelection(p.x, p.y, p.z, 0.05f, gap);
            loop.exec();
            char name[64]; std::snprintf(name, sizeof name, "surface seed#%zu gap %.1f", pick, gap);
            report(name, res, t.nsecsElapsed() / 1e6);
            QObject::disconnect(c);
        }
    }

    NoiseFilter noise(cloud.get());
    {
        QEventLoop loop; SelectionResult res; QElapsedTimer t;
        QObject::connect(&noise, &NoiseFilter::detectionComplete,
                         [&](SelectionResult r) { res = std::move(r); loop.quit(); });
        t.start();
        noise.startDetection(2.0f, 0.10f);
        loop.exec();
        report("noise filter", res, t.nsecsElapsed() / 1e6);
    }
    return 0;
}
