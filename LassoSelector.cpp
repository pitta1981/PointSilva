#include "LassoSelector.h"
#include "ParallelFor.h"
#include <vtkCamera.h>
#include <vtkMatrix4x4.h>
#include <vtkNew.h>
#include <QtConcurrent/QtConcurrent>
#include <QFutureWatcher>
#include <QThreadPool>
#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>

LassoSelector::LassoSelector(ICloudSource* cloud, QObject* parent)
    : QObject(parent), cloud_(cloud) {}

namespace {

// ── pip — ray-casting point-in-polygon (2D screen space) ─────────────────────
//   The reference test: everything below either calls it or is arranged to
//   agree with it.

bool pip(float px, float py, const std::vector<std::array<int,2>>& poly)
{
    const int n = static_cast<int>(poly.size());
    bool inside = false;
    for (int i = 0, j = n-1; i < n; j = i++) {
        const float xi = poly[i][0], yi = poly[i][1];
        const float xj = poly[j][0], yj = poly[j][1];
        if (((yi > py) != (yj > py)) &&
            (px < (xj-xi)*(py-yi)/(yj-yi) + xi))
            inside = !inside;
    }
    return inside;
}

// ── LassoQuery ───────────────────────────────────────────────────────────────
//   The polygon, the camera it was drawn through, and a rasterised
//   classification of the screen that turns the per-point test from
//   O(polygon vertices) into one table lookup.
//
//   A freehand lasso has a vertex every couple of pixels of mouse travel —
//   hundreds of them — and the ray-casting test walks all of them for every
//   point of every candidate node. The screen, though, only has so many
//   pixels, and all the points that project into one pixel get the same answer
//   unless a polygon edge passes through (or right next to) that pixel. So the
//   answer is computed once per pixel:
//
//     Outside / Inside   no edge comes near this pixel: every point landing
//                        in it is outside / inside. No further test.
//     Edge               an edge touches this pixel or one of its neighbours:
//                        points landing here are tested exactly, with pip().
//
//   The result is therefore the same set of points pip() alone would select;
//   only the edge pixels — a thin band along the outline — pay its cost.
//
//   Two summed-area tables over the same grid answer "is this whole screen
//   rectangle Inside?" and "… Outside?" in O(1), which is what lets a node
//   whose projected box is entirely inside the lasso be selected without
//   reading a single one of its points, and one entirely outside be skipped
//   together with its whole subtree.
struct LassoQuery {
    enum : uint8_t { Outside = 0, Inside = 1, Edge = 2 };

    double mvp[16];
    int    W = 0, H = 0;
    std::vector<std::array<int,2>> poly;
    double lxmin = 0, lxmax = 0, lymin = 0, lymax = 0;   // polygon bbox

    // Grid: pixels [gx0, gx0+gw) × [gy0, gy0+gh). Everything outside it is Outside.
    int gx0 = 0, gy0 = 0, gw = 0, gh = 0;
    std::vector<uint8_t>  cls;
    std::vector<uint32_t> sumInside, sumOutside;   // (gw+1)×(gh+1) summed-area tables

    uint8_t classOf(int px, int py) const {
        const int x = px - gx0, y = py - gy0;
        if (x < 0 || y < 0 || x >= gw || y >= gh) return Outside;
        return cls[static_cast<size_t>(y) * gw + x];
    }

    void build();

    // Count of `table` pixels in grid-local rectangle [x0,x1]×[y0,y1] (inclusive).
    uint32_t rectSum(const std::vector<uint32_t>& table, int x0, int y0, int x1, int y1) const {
        const size_t s = static_cast<size_t>(gw) + 1;
        return table[static_cast<size_t>(y1 + 1) * s + (x1 + 1)]
             - table[static_cast<size_t>(y0)     * s + (x1 + 1)]
             - table[static_cast<size_t>(y1 + 1) * s + x0]
             + table[static_cast<size_t>(y0)     * s + x0];
    }

    // Classification of a whole screen-space rectangle (continuous coords).
    //   Inside   every point that projects into it is selected
    //   Outside  none is
    //   Edge     has to be decided point by point
    uint8_t classOfRect(double xmin, double xmax, double ymin, double ymax) const;
};

void LassoQuery::build()
{
    lxmin = W; lxmax = -1.0; lymin = H; lymax = -1.0;
    for (const auto& p : poly) {
        lxmin = std::min<double>(lxmin, p[0]); lxmax = std::max<double>(lxmax, p[0]);
        lymin = std::min<double>(lymin, p[1]); lymax = std::max<double>(lymax, p[1]);
    }

    // Grid = polygon bbox grown by the edge band, clipped to the viewport
    // (a point is only ever selected if it projects inside the viewport).
    const int x0 = std::max(0,     static_cast<int>(std::floor(lxmin)) - 2);
    const int y0 = std::max(0,     static_cast<int>(std::floor(lymin)) - 2);
    const int x1 = std::min(W - 1, static_cast<int>(std::floor(lxmax)) + 2);
    const int y1 = std::min(H - 1, static_cast<int>(std::floor(lymax)) + 2);
    if (x1 < x0 || y1 < y0) { gw = gh = 0; return; }
    gx0 = x0; gy0 = y0; gw = x1 - x0 + 1; gh = y1 - y0 + 1;

    static constexpr uint8_t Unknown = 3;
    cls.assign(static_cast<size_t>(gw) * gh, Unknown);

    // ── 1. Edge band ─────────────────────────────────────────────────────────
    // For every polygon edge and every pixel row it crosses, the span of
    // pixels the segment passes through in that row — widened by one pixel on
    // every side (left, right, the row above and the row below), so that a
    // point exactly on a pixel border, or within rounding distance of an edge
    // that runs just outside its pixel, is always inside the band.
    auto markRow = [&](int row, double xa, double xb) {
        int a = static_cast<int>(std::floor(std::min(xa, xb))) - 1 - gx0;
        int b = static_cast<int>(std::floor(std::max(xa, xb))) + 1 - gx0;
        a = std::max(a, 0); b = std::min(b, gw - 1);
        if (a > b) return;
        for (int y = row - 1 - gy0; y <= row + 1 - gy0; ++y) {
            if (y < 0 || y >= gh) continue;
            std::fill(cls.begin() + static_cast<ptrdiff_t>(static_cast<size_t>(y) * gw + a),
                      cls.begin() + static_cast<ptrdiff_t>(static_cast<size_t>(y) * gw + b + 1),
                      uint8_t{Edge});
        }
    };
    const int n = static_cast<int>(poly.size());
    for (int i = 0, j = n - 1; i < n; j = i++) {
        const double xi = poly[i][0], yi = poly[i][1];
        const double xj = poly[j][0], yj = poly[j][1];
        const double ylo = std::min(yi, yj), yhi = std::max(yi, yj);
        const int r0 = static_cast<int>(std::floor(ylo)) - 1;
        const int r1 = static_cast<int>(std::floor(yhi)) + 1;
        for (int r = r0; r <= r1; ++r) {
            if (yi == yj) { markRow(r, xi, xj); continue; }
            // Part of the segment inside the row's band [r, r+1] (clamped to
            // the segment, so the rows just past either end mark its endpoint).
            const double ya = std::clamp<double>(r,     ylo, yhi);
            const double yb = std::clamp<double>(r + 1, ylo, yhi);
            const double xa = xi + (xj - xi) * (ya - yi) / (yj - yi);
            const double xb = xi + (xj - xi) * (yb - yi) / (yj - yi);
            markRow(r, xa, xb);
        }
    }

    // ── 2. Everything else: one exact test per run ───────────────────────────
    // A run of consecutive non-edge pixels in a row is not touched by any
    // edge, so it lies wholly on one side of the outline: testing one point
    // of it classifies all of it.
    for (int y = 0; y < gh; ++y) {
        uint8_t* row = cls.data() + static_cast<size_t>(y) * gw;
        for (int x = 0; x < gw; ) {
            if (row[x] != Unknown) { ++x; continue; }
            int e = x;
            while (e < gw && row[e] == Unknown) ++e;
            const bool in = pip(static_cast<float>(gx0 + x) + 0.5f,
                                static_cast<float>(gy0 + y) + 0.5f, poly);
            std::fill(row + x, row + e, uint8_t(in ? Inside : Outside));
            x = e;
        }
    }

    // ── 3. Summed-area tables ────────────────────────────────────────────────
    const size_t s = static_cast<size_t>(gw) + 1;
    sumInside.assign(s * (static_cast<size_t>(gh) + 1), 0u);
    sumOutside.assign(s * (static_cast<size_t>(gh) + 1), 0u);
    for (int y = 0; y < gh; ++y) {
        uint32_t runIn = 0, runOut = 0;
        const uint8_t* row = cls.data() + static_cast<size_t>(y) * gw;
        for (int x = 0; x < gw; ++x) {
            runIn  += (row[x] == Inside);
            runOut += (row[x] == Outside);
            sumInside [static_cast<size_t>(y + 1) * s + (x + 1)] =
                sumInside [static_cast<size_t>(y) * s + (x + 1)] + runIn;
            sumOutside[static_cast<size_t>(y + 1) * s + (x + 1)] =
                sumOutside[static_cast<size_t>(y) * s + (x + 1)] + runOut;
        }
    }
}

uint8_t LassoQuery::classOfRect(double xmin, double xmax, double ymin, double ymax) const
{
    if (gw == 0) return Outside;

    // Pixels the rectangle touches, in grid coordinates. Grown by a hair: the
    // rectangle comes from projecting a box's corners, and a point inside the
    // box may project a rounding error outside it.
    static constexpr double kSlack = 1e-6;
    const double fx0 = std::floor(xmin - kSlack), fx1 = std::floor(xmax + kSlack);
    const double fy0 = std::floor(ymin - kSlack), fy1 = std::floor(ymax + kSlack);
    const bool withinGrid = fx0 >= gx0 && fy0 >= gy0
                         && fx1 <= gx0 + gw - 1 && fy1 <= gy0 + gh - 1;

    const int x0 = static_cast<int>(std::max<double>(fx0, gx0)) - gx0;
    const int y0 = static_cast<int>(std::max<double>(fy0, gy0)) - gy0;
    const int x1 = static_cast<int>(std::min<double>(fx1, gx0 + gw - 1)) - gx0;
    const int y1 = static_cast<int>(std::min<double>(fy1, gy0 + gh - 1)) - gy0;
    if (x1 < x0 || y1 < y0) return Outside;      // misses the grid altogether

    const uint32_t area = static_cast<uint32_t>(x1 - x0 + 1) * static_cast<uint32_t>(y1 - y0 + 1);
    // Whatever falls outside the grid is Outside by construction, so only the
    // clipped part needs checking for "all outside"; "all inside" additionally
    // needs the rectangle not to stick out of the grid.
    if (rectSum(sumOutside, x0, y0, x1, y1) == area) return Outside;
    if (withinGrid && rectSum(sumInside, x0, y0, x1, y1) == area) return Inside;
    return Edge;
}

// ── Box classification ───────────────────────────────────────────────────────
//   Where a node's bounding box stands relative to the lasso, decided from its
//   eight corners alone.
//
//   Clip-space coordinates (x_c, y_c, w) are linear in the point's position,
//   so any linear inequality on them that holds at all eight corners holds for
//   every point inside the box. That gives three exact shortcuts:
//
//     • w ≤ 0 at every corner: the whole box is behind the camera plane. The
//       per-point test rejects such points one by one; here the node and its
//       subtree are rejected at once, without being read.
//     • the box is entirely on the outer side of one of the four planes through
//       the eye and an edge of the lasso's bounding rectangle: every point in
//       front of the camera projects outside that rectangle. Rejected likewise.
//       (This is the only test available for a box that straddles the camera
//       plane, whose projection is not a bounded rectangle.)
//     • every corner in front of the camera: the projection is the bounding
//       rectangle of the projected corners, which is then looked up in the
//       raster classification (LassoQuery::classOfRect).
//
//   Without the first two, a camera placed inside the cloud made every node
//   behind it a "cannot tell" case to be read and tested in full — on a large
//   survey, most of the file for a lasso around a few hundred points.
enum class BoxClass { Outside, Inside, Partial };

BoxClass classifyBox(const float* bmin, const float* bmax, const LassoQuery& q)
{
    const double* m = q.mvp;
    // Lasso bounding rectangle as slopes in clip space: sx < lxmin ⇔ x_c < aL·w (w > 0).
    const double aL = 2.0 * q.lxmin / q.W - 1.0, aR = 2.0 * q.lxmax / q.W - 1.0;
    const double aB = 2.0 * q.lymin / q.H - 1.0, aT = 2.0 * q.lymax / q.H - 1.0;

    int behind = 0, left = 0, right = 0, below = 0, above = 0;
    double xmin =  std::numeric_limits<double>::max(), xmax = -xmin;
    double ymin =  std::numeric_limits<double>::max(), ymax = -ymin;

    for (int c = 0; c < 8; ++c) {
        const double x = (c & 1) ? bmax[0] : bmin[0];
        const double y = (c & 2) ? bmax[1] : bmin[1];
        const double z = (c & 4) ? bmax[2] : bmin[2];
        const double w  = m[12]*x + m[13]*y + m[14]*z + m[15];
        const double xc = m[0]*x + m[1]*y + m[2]*z + m[3];
        const double yc = m[4]*x + m[5]*y + m[6]*z + m[7];
        behind += (w <= 0.0);
        left   += (xc - aL * w < 0.0);
        right  += (xc - aR * w > 0.0);
        below  += (yc - aB * w < 0.0);
        above  += (yc - aT * w > 0.0);
        if (w > 0.0) {
            const double sx = (xc / w + 1.0) * 0.5 * q.W;
            const double sy = (yc / w + 1.0) * 0.5 * q.H;
            xmin = std::min(xmin, sx); xmax = std::max(xmax, sx);
            ymin = std::min(ymin, sy); ymax = std::max(ymax, sy);
        }
    }

    if (behind == 8) return BoxClass::Outside;
    if (left == 8 || right == 8 || below == 8 || above == 8) return BoxClass::Outside;
    if (behind > 0) return BoxClass::Partial;       // straddles the camera plane

    switch (q.classOfRect(xmin, xmax, ymin, ymax)) {
        case LassoQuery::Outside: return BoxClass::Outside;
        case LassoQuery::Inside:  return BoxClass::Inside;
        default:                  return BoxClass::Partial;
    }
}

struct Candidate {
    int  node;
    bool all;      // every point of the node is selected: no need to read them
};

// ── collectCandidates (Phase 1) ───────────────────────────────────────────────
// Metadata-only DFS: no point data is loaded. A node's box is classified
// against the lasso as a whole:
//   outside → the node and its entire subtree are skipped (children lie inside
//             their parent's box);
//   inside  → the node and its entire subtree are selected in full;
//   neither → its points are tested one by one, and its children classified
//             in their own right.
void collectCandidates(const ICloudSource* cloud, int nodeIdx, const LassoQuery& q,
                       bool inheritedAll, std::vector<Candidate>& out)
{
    const NodeDesc& nd = cloud->node(nodeIdx);

    bool all = inheritedAll;
    if (!all) {
        const BoxClass c = classifyBox(nd.bmin, nd.bmax, q);
        if (c == BoxClass::Outside) return;
        all = (c == BoxClass::Inside);
    }

    if (nd.pointCount > 0)
        out.push_back(Candidate{ nodeIdx, all });
    for (int c = 0; c < 8; ++c)
        if (nd.childIdx[c] >= 0)
            collectCandidates(cloud, nd.childIdx[c], q, all, out);
}

} // namespace

// ── startSelection ────────────────────────────────────────────────────────────

void LassoSelector::startSelection(
    const std::vector<std::array<int,2>>& polygon,
    vtkCamera* camera,
    int W, int H)
{
    if (running_ || polygon.size() < 3 || W <= 0 || H <= 0) return;
    running_ = true;

    const double aspect = static_cast<double>(W) / H;
    double clippingRange[2];
    camera->GetClippingRange(clippingRange);

    // Snapshot the MVP matrix on the main thread (vtkCamera is not thread-safe).
    // Everything after this line runs on the worker: the UI thread does not
    // wait for the polygon to be rasterised or the tree to be walked.
    auto query = std::make_shared<LassoQuery>();
    {
        vtkNew<vtkMatrix4x4> mvpMat;
        mvpMat->DeepCopy(camera->GetCompositeProjectionTransformMatrix(
            aspect, clippingRange[0], clippingRange[1]));
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c)
                query->mvp[r*4+c] = mvpMat->GetElement(r, c);
    }
    query->W = W; query->H = H;
    query->poly = polygon;

    ICloudSource* cloud = cloud_;
    QPointer<LassoSelector> self(this);

    auto* watcher = new QFutureWatcher<SelectionResult>(this);
    connect(watcher, &QFutureWatcher<SelectionResult>::finished, this,
            [this, self, watcher]() {
                if (self) {
                    running_ = false;
                    // takeResult(): the index lists are moved out of the
                    // future, not copied (a large selection is hundreds of MB).
                    emit selectionComplete(watcher->future().takeResult());
                }
                watcher->deleteLater();
            });

    watcher->setFuture(QtConcurrent::run([cloud, query]() -> SelectionResult {
        LassoQuery& q = *query;
        q.build();

        SelectionResult result;
        if (q.gw == 0 || cloud->nodeCount() == 0) return result;

        // ── Phase 1: metadata-only DFS ───────────────────────────────────────
        std::vector<Candidate> candidates;
        collectCandidates(cloud, 0, q, false, candidates);
        if (candidates.empty()) return result;

        // ── Phase 2: parallel point testing ──────────────────────────────────
        // One slot per candidate, each written by exactly one task: no lock,
        // no reduce step, and the result does not depend on scheduling.
        std::vector<std::vector<uint32_t>> selected(candidates.size());

        // Read-ahead: a cold node costs a page-fault round trip per reader
        // thread; asking for the next few dozen nodes up front lets the disk
        // work on a queue instead of one request per thread. (Nodes taken
        // whole are never read, so they are not asked for.)
        static constexpr int kReadAhead = 48;
        const int nCand = static_cast<int>(candidates.size());
        auto prefetch = [&](int i) {
            if (i < nCand && !candidates[static_cast<size_t>(i)].all)
                cloud->prefetchNode(candidates[static_cast<size_t>(i)].node);
        };
        for (int i = 0; i < std::min(kReadAhead, nCand); ++i) prefetch(i);

        const double* m = q.mvp;
        const double  W = q.W, H = q.H;

        parallelFor(QThreadPool::globalInstance(), nCand, [&](int ci) {
            prefetch(ci + kReadAhead);

            const Candidate cand  = candidates[static_cast<size_t>(ci)];
            const uint32_t  count = cloud->nodeDataCount(cand.node);
            if (count == 0) return;
            std::vector<uint32_t>& sel = selected[static_cast<size_t>(ci)];

            if (cand.all) {
                sel.resize(count);
                std::iota(sel.begin(), sel.end(), 0u);
                return;
            }

            // Prefer zero-copy mmap pointer; fall back to allocating load.
            std::vector<Point3f> buf;
            const Point3f* pts = cloud->nodeDataView(cand.node);
            uint32_t n = count;
            if (!pts) {
                if (!cloud->loadNodeData(cand.node, buf)) return;
                pts = buf.data();
                n   = std::min<uint32_t>(count, static_cast<uint32_t>(buf.size()));
            }

            sel.reserve(n / 16);
            for (uint32_t i = 0; i < n; ++i) {
                const double x = pts[i].x, y = pts[i].y, z = pts[i].z;
                const double w = m[12]*x + m[13]*y + m[14]*z + m[15];
                if (w <= 0.0) continue;                       // behind the camera
                const double sx = ((m[0]*x + m[1]*y + m[2]*z + m[3]) / w + 1.0) * 0.5 * W;
                const double sy = ((m[4]*x + m[5]*y + m[6]*z + m[7]) / w + 1.0) * 0.5 * H;
                if (!(sx >= 0 && sx < W && sy >= 0 && sy < H)) continue;

                const uint8_t c = q.classOf(static_cast<int>(sx), static_cast<int>(sy));
                if (c == LassoQuery::Inside
                    || (c == LassoQuery::Edge
                        && pip(static_cast<float>(sx), static_cast<float>(sy), q.poly)))
                    sel.push_back(i);
            }
        });

        result.byNode.reserve(candidates.size());
        for (size_t ci = 0; ci < candidates.size(); ++ci) {
            if (selected[ci].empty()) continue;
            result.totalSelected += selected[ci].size();
            result.byNode.emplace(candidates[ci].node, std::move(selected[ci]));
        }
        return result;
    }));
}
