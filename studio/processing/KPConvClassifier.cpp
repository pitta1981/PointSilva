#include "KPConvClassifier.h"
#include "CloudStats.h"
#include "OocCloud.h"
#include "PointAttributes.h"
#include <onnxruntime_cxx_api.h>
#include <QThreadPool>
#include <QThread>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <QDebug>
#include <algorithm>
#include <array>
#include <atomic>
#include <mutex>
#include <thread>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <limits>
#include <random>
#include <unordered_map>

// ── ONNX Runtime model fixed dimensions ──────────────────────────────────────
static constexpr int N1 = 128;
static constexpr int N2 = 32;
static constexpr int N3 = 8;
static constexpr int K  = 25;   // max neighbours per query point

// ── Voxel sizes / search radii (from training config) ────────────────────────
static constexpr float VS1 = 0.20f, VS2 = 0.40f, VS3 = 0.80f;
static constexpr float R1  = 0.50f, R2  = 1.00f, R3  = 2.00f;

// ── Tiled inference parameters ───────────────────────────────────────────────
//   The tile radius is a startClassification() argument (toolbar-adjustable).
//   Its default, 3 m, replaced a former 6 m (assumed training sphere_radius,
//   never verified — no training script is available).  It was calibrated
//   against the model's own BatchNorm running statistics on a real urban
//   cloud (Piazza, 311 tiles): the feature distribution at all three encoder
//   levels is closest to the training one for tiles of 2.5–3.5 m, with the
//   minimum at 3 m.  At 6 m the 128 level-1 centres are spread too thin and
//   the model labels most surfaces (façades and ground alike) as "poles".
//
//   Tile centres lie on a grid of TILE_STRIDE_RATIO · tileRadius (only the
//   cells that actually hold points to classify), so every such point is
//   within stride·√3/2 ≈ 0.58·tileRadius of a tile centre, i.e. well inside
//   at least one tile.
static constexpr float TILE_STRIDE_RATIO = 2.0f / 3.0f;
// V2 tiling, tuned on the v4 model (Lille2): stride = tileRadius, with each
// centre at the mean of its cell's points rather than the cell centre, and
// cells under V2_MIN_TILE_POINTS skipped: 7050 → 3560 tiles on Lille2 vs
// a 2/3 stride. Don't go past it: at 1.1·tileRadius accuracy drops (83.6%
// in the v2 test).
// Points the centroids leave uncovered get a tile of their own (step 3).
static constexpr float V2_TILE_STRIDE_RATIO = 1.0f;
static constexpr int   V2_MIN_TILE_POINTS   = 20;
// V2 context-only margin around each tile core: 1 m (1.5 m for a little
// more accuracy margin) rather than a whole tileRadius, which made each
// tile ~8× its core's points, ~87% of them context only.
static constexpr float V2_CONTEXT_M = 1.0f;
// Upper bound on voxels in the query region (radius + tileRadius).  Each costs
// ~80 B (accumulator + hash entry), so this keeps the grid under ~1.5 GB;
// beyond it the user must increase the spacing or reduce the radius.
static constexpr size_t MAX_VOXELS = 20'000'000;

// ── OrtState pimpl ───────────────────────────────────────────────────────────
struct OrtState {
    Ort::Env        env{ ORT_LOGGING_LEVEL_WARNING, "KPConv" };
    std::unique_ptr<Ort::Session> session;
    Ort::MemoryInfo memInfo = Ort::MemoryInfo::CreateCpu(OrtDeviceAllocator,
                                                          OrtMemTypeCPU);
};

// ── Class metadata ────────────────────────────────────────────────────────────

const char* KPConvClassifier::className(int c)
{
    static const char* names[NUM_CLASSES] = {
        "unclassified", "ground", "buildings", "poles",
        "bollards", "trash_cans", "barriers", "pedestrians",
        "cars", "natural", "stairs", "roofs", "windows"
    };
    if (c < 0 || c >= NUM_CLASSES) return "?";
    return names[c];
}

void KPConvClassifier::classColor(int c, uint8_t& r, uint8_t& g, uint8_t& b)
{
    static const uint8_t lut[NUM_CLASSES][3] = {
        { 128, 128, 128 },   // 0 unclassified — gray
        { 180, 120,  60 },   // 1 ground        — tan
        {  60, 100, 220 },   // 2 buildings     — blue
        { 240, 220,  30 },   // 3 poles         — yellow
        { 255, 140,   0 },   // 4 bollards      — orange
        { 180,   0, 220 },   // 5 trash_cans    — purple
        { 220,  30,  30 },   // 6 barriers      — red
        { 255, 100, 200 },   // 7 pedestrians   — pink
        {   0, 220, 220 },   // 8 cars          — cyan
        {  30, 180,  60 },   // 9 natural       — green
        { 150, 150, 190 },   // 10 stairs       — lavender
        { 140,  40,  40 },   // 11 roofs        — brick
        { 120, 200, 255 },   // 12 windows      — light blue
    };
    if (c < 0 || c >= NUM_CLASSES) { r = g = b = 200; return; }
    r = lut[c][0]; g = lut[c][1]; b = lut[c][2];
}

// ── Constructor / destructor ──────────────────────────────────────────────────

KPConvClassifier::KPConvClassifier(ICloudSource* cloud, QObject* parent)
    : QObject(parent), cloud_(cloud)
{}

void KPConvClassifier::setModelPath(const QString& path)
{
    if (path == modelPath_) return;
    modelPath_ = path;
    ort_.reset();   // force re-init with new model on next call

    QString err;
    if (initOrt(&err)) emit modelLoaded();
    // A failure here is silent: startClassification() re-attempts initOrt()
    // and reports the same error through classificationFailed() when the
    // user actually tries to classify.
}

void KPConvClassifier::setStatsPath(const QString& cloudPath)
{
    if (cloudPath == statsPath_) return;
    statsPath_ = cloudPath;
    reflReady_ = false;
}

KPConvClassifier::~KPConvClassifier() = default;

// ── softmaxRows ───────────────────────────────────────────────────────────────
//   Logits rows are modelClasses_ wide (10 for v1/v2, 13 for v4); `probs` is
//   always NUM_CLASSES wide so the voting code is model-agnostic. Classes the
//   model doesn't emit stay at probability 0.
void KPConvClassifier::softmaxRows(const float* logits, int n, std::vector<float>& probs) const
{
    const int mc = modelClasses_;
    probs.assign(static_cast<size_t>(n) * NUM_CLASSES, 0.f);
    for (int i = 0; i < n; ++i) {
        const float* row = logits + size_t(i) * mc;
        float*       out = probs.data() + size_t(i) * NUM_CLASSES;
        const float  mx  = *std::max_element(row, row + mc);
        float sum = 0.f;
        for (int c = 0; c < mc; ++c) sum += (out[c] = std::exp(row[c] - mx));
        for (int c = 0; c < mc; ++c) out[c] /= sum;
    }
}

// ── ORT lazy init ─────────────────────────────────────────────────────────────

bool KPConvClassifier::initOrt(QString* err)
{
    if (ort_ && ort_->session) return true;

    try {
        ort_ = std::make_unique<OrtState>();
        Ort::SessionOptions opts;
        // Tiles are classified concurrently (see startClassification), one
        // single-threaded ORT run per worker: measured 145 → 91 ms/tile
        // (M1, 8 workers × 1 thread vs 1 worker × 4 threads).
        int intra = 1;
        if (const char* e = std::getenv("KPCONV_INTRA")) intra = std::max(1, std::atoi(e));
        opts.AddConfigEntry("session.intra_op.allow_spinning", "0");
        opts.SetIntraOpNumThreads(intra);
        opts.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
#ifdef _WIN32
        const std::wstring nativeModelPath = modelPath_.toStdWString();
#else
        const std::string nativeModelPath = modelPath_.toStdString();
#endif
        ort_->session = std::make_unique<Ort::Session>(
            ort_->env,
            nativeModelPath.c_str(),
            opts);

        // Content sniffing (see ModelKind's doc comment): decide V1 vs V2
        // from the graph's own first input name, not the file name.
        Ort::AllocatorWithDefaultOptions alloc;
        inNames_.clear();
        const size_t nIn = ort_->session->GetInputCount();
        inNames_.reserve(nIn);
        for (size_t i = 0; i < nIn; ++i)
            inNames_.emplace_back(ort_->session->GetInputNameAllocated(i, alloc).get());
        outName_ = ort_->session->GetOutputNameAllocated(0, alloc).get();

        // Class count comes from the logits' last dim (10 for v1/v2, 13 for v4).
        {
            const auto shape = ort_->session->GetOutputTypeInfo(0)
                                   .GetTensorTypeAndShapeInfo().GetShape();
            const int64_t nc = shape.empty() ? 0 : shape.back();
            if (nc < 1 || nc > NUM_CLASSES) {
                if (err) *err = QString("Il modello emette %1 classi (supportate: 1-%2)")
                                    .arg(nc).arg(NUM_CLASSES);
                ort_.reset();
                return false;
            }
            modelClasses_ = static_cast<int>(nc);
        }

        modelKind_ = (!inNames_.empty() && inNames_[0] == "feats") ? ModelKind::V2
                                                                    : ModelKind::V1;
        if (modelKind_ == ModelKind::V2)
            v2Contract_ = loadV2Contract(modelPath_);
    } catch (const Ort::Exception& ex) {
        if (err) *err = QString("ORT init: ") + ex.what();
        ort_.reset();
        return false;
    }
    return true;
}

// ── V2 contract sidecar ───────────────────────────────────────────────────────

V2Contract KPConvClassifier::loadV2Contract(const QString& onnxPath)
{
    V2Contract c;   // defaults match the first shipped v2 model

    const QFileInfo fi(onnxPath);
    const QString base = fi.path() + "/" + fi.completeBaseName();
    QString jsonPath = base + ".json";
    if (!QFile::exists(jsonPath)) jsonPath = base + "_onnx_contract.json";
    if (!QFile::exists(jsonPath)) return c;

    QFile f(jsonPath);
    if (!f.open(QIODevice::ReadOnly)) return c;
    const QJsonObject o = QJsonDocument::fromJson(f.readAll()).object();
    if (o.isEmpty()) return c;

    auto arr4 = [&](const char* key, float* out) {
        const QJsonArray a = o.value(key).toArray();
        if (a.size() != 4) return;
        for (int i = 0; i < 4; ++i) out[i] = static_cast<float>(a[i].toDouble());
    };
    arr4("level_voxel_m", c.levelVoxel);
    arr4("level_radius_m", c.levelRadius);
    if (const QJsonArray a = o.value("k_self").toArray(); a.size() == 4)
        for (int i = 0; i < 4; ++i) c.kSelf[i] = a[i].toInt();
    if (o.contains("k_down")) c.kDown = o.value("k_down").toInt();
    if (o.contains("recommended_buffer_m"))
        c.recommendedBufferM = static_cast<float>(o.value("recommended_buffer_m").toDouble());
    if (o.contains("region_points"))
        c.regionPointsCap = o.value("region_points").toInt();
    return c;
}

// ── Spatial helpers ───────────────────────────────────────────────────────────

std::vector<int> KPConvClassifier::voxelDownsample(const std::vector<Xyz>& xyz,
                                                    float voxelSize, int maxOut)
{
    std::unordered_map<int64_t, int> grid;
    grid.reserve(xyz.size());
    std::vector<int> result;

    for (int i = 0; i < static_cast<int>(xyz.size()); ++i) {
        int vx = static_cast<int>(std::floor(xyz[i][0] / voxelSize)) + 32768;
        int vy = static_cast<int>(std::floor(xyz[i][1] / voxelSize)) + 32768;
        int vz = static_cast<int>(std::floor(xyz[i][2] / voxelSize)) + 32768;
        int64_t key = (int64_t(vx) << 40) | (int64_t(vy) << 20) | int64_t(vz);
        if (grid.emplace(key, i).second) {
            result.push_back(i);
            if (static_cast<int>(result.size()) >= maxOut) break;
        }
    }
    return result;
}

std::vector<int64_t> KPConvClassifier::radiusSearchFlat(
    const std::vector<Xyz>& query,
    const std::vector<Xyz>& support,
    float radius, int k)
{
    const int Nq = static_cast<int>(query.size());
    const int Ns = static_cast<int>(support.size());
    const float r2 = radius * radius;

    std::vector<int64_t> out(static_cast<size_t>(Nq) * k, int64_t(-1));

    std::vector<std::pair<float, int>> buf;
    buf.reserve(Ns);

    for (int q = 0; q < Nq; ++q) {
        buf.clear();
        for (int s = 0; s < Ns; ++s) {
            float dx = query[q][0] - support[s][0];
            float dy = query[q][1] - support[s][1];
            float dz = query[q][2] - support[s][2];
            float d  = dx*dx + dy*dy + dz*dz;
            if (d <= r2) buf.push_back({ d, s });
        }
        int keep = std::min(static_cast<int>(buf.size()), k);
        if (keep > 1) std::partial_sort(buf.begin(), buf.begin() + keep, buf.end());
        for (int ki = 0; ki < keep; ++ki)
            out[q * k + ki] = buf[ki].second;
    }
    return out;
}

std::vector<int64_t> KPConvClassifier::nearestNeighbour(
    const std::vector<Xyz>& query,
    const std::vector<Xyz>& support)
{
    const int Nq = static_cast<int>(query.size());
    const int Ns = static_cast<int>(support.size());
    std::vector<int64_t> out(Nq, 0);
    if (Nq == 0 || Ns == 0) return out;

    // Small support sets: brute force beats building a grid.
    if (Ns <= 64) {
        for (int q = 0; q < Nq; ++q) {
            float best = 1e30f;
            int   bIdx = 0;
            for (int s = 0; s < Ns; ++s) {
                const float dx = query[q][0] - support[s][0];
                const float dy = query[q][1] - support[s][1];
                const float dz = query[q][2] - support[s][2];
                const float d  = dx*dx + dy*dy + dz*dz;
                if (d < best) { best = d; bIdx = s; }
            }
            out[q] = bIdx;
        }
        return out;
    }

    // Exact grid-accelerated 1-NN. Cell size is chosen so a cell holds ~2
    // support points on average, from the support's bounding-box volume.
    float lo[3] = { support[0][0], support[0][1], support[0][2] };
    float hi[3] = { lo[0], lo[1], lo[2] };
    for (const auto& p : support)
        for (int a = 0; a < 3; ++a) { lo[a] = std::min(lo[a], p[a]); hi[a] = std::max(hi[a], p[a]); }
    const float ext[3] = { hi[0]-lo[0], hi[1]-lo[1], hi[2]-lo[2] };
    const float vol = std::max(ext[0], 1e-3f) * std::max(ext[1], 1e-3f) * std::max(ext[2], 1e-3f);
    // Flat scenes (ground tiles) have a tiny z extent: fall back to the 2-D area.
    const float area = std::max(ext[0], 1e-3f) * std::max(ext[1], 1e-3f);
    const float h = std::max(1e-3f, ext[2] < 0.05f * std::max(ext[0], ext[1])
                                        ? std::sqrt(2.f * area / Ns)
                                        : std::cbrt(2.f * vol / Ns));
    const float inv = 1.f / h;
    const int gx = int(ext[0] * inv) + 1, gy = int(ext[1] * inv) + 1, gz = int(ext[2] * inv) + 1;
    const int64_t nCells = int64_t(gx) * gy * gz;
    if (nCells > (int64_t(1) << 26)) {   // degenerate extent — keep it simple and safe
        for (int q = 0; q < Nq; ++q) {
            float best = 1e30f; int bIdx = 0;
            for (int s = 0; s < Ns; ++s) {
                const float dx = query[q][0]-support[s][0], dy = query[q][1]-support[s][1],
                            dz = query[q][2]-support[s][2];
                const float d = dx*dx + dy*dy + dz*dz;
                if (d < best) { best = d; bIdx = s; }
            }
            out[q] = bIdx;
        }
        return out;
    }
    auto cellOf = [&](float v, int a, int g) {
        return std::clamp(int(std::floor((v - lo[a]) * inv)), 0, g - 1);
    };
    // CSR layout: cellStart[c]..cellStart[c+1] index into `items` (ascending s).
    std::vector<int> cellStart(size_t(nCells) + 1, 0), items(Ns);
    std::vector<int> cellIdx(Ns);
    for (int s = 0; s < Ns; ++s) {
        cellIdx[s] = (cellOf(support[s][2], 2, gz) * gy + cellOf(support[s][1], 1, gy)) * gx
                   +  cellOf(support[s][0], 0, gx);
        ++cellStart[cellIdx[s] + 1];
    }
    for (int64_t c = 0; c < nCells; ++c) cellStart[c + 1] += cellStart[c];
    std::vector<int> fill(cellStart.begin(), cellStart.end() - 1);
    for (int s = 0; s < Ns; ++s) items[fill[cellIdx[s]]++] = s;

    const int maxRing = std::max({ gx, gy, gz });
    for (int q = 0; q < Nq; ++q) {
        const float qx = query[q][0], qy = query[q][1], qz = query[q][2];
        const int cx = cellOf(qx, 0, gx), cy = cellOf(qy, 1, gy), cz = cellOf(qz, 2, gz);
        float best = 1e30f;
        int   bIdx = 0;
        for (int r = 0; r <= maxRing; ++r) {
            // Everything not yet scanned is farther than (r-1)*h + slack from
            // the query; a query outside the support box (clamped cell) only
            // makes that bound looser, so the stop test below stays exact
            // when measured from the clamped-cell ring boundary.
            for (int z = std::max(cz - r, 0); z <= std::min(cz + r, gz - 1); ++z)
            for (int y = std::max(cy - r, 0); y <= std::min(cy + r, gy - 1); ++y)
            for (int x = std::max(cx - r, 0); x <= std::min(cx + r, gx - 1); ++x) {
                // Only the shell of ring r (inner cells were scanned earlier).
                if (std::max({ std::abs(x - cx), std::abs(y - cy), std::abs(z - cz) }) != r) continue;
                const int c = (z * gy + y) * gx + x;
                for (int i = cellStart[c]; i < cellStart[c + 1]; ++i) {
                    const int s = items[i];
                    const float dx = qx - support[s][0];
                    const float dy = qy - support[s][1];
                    const float dz = qz - support[s][2];
                    const float d  = dx*dx + dy*dy + dz*dz;
                    if (d < best || (d == best && s < bIdx)) { best = d; bIdx = s; }
                }
            }
            // Unscanned points lie in ring >= r+1, hence at least r*h away
            // from the query along some axis (query is inside its own cell,
            // or outside the box — then the distance is only larger).
            const float safe = r * h;
            if (best <= safe * safe) break;
        }
        out[q] = bIdx;
    }
    return out;
}

std::vector<int64_t> KPConvClassifier::radiusSearchGrid(
    const std::vector<Xyz>& query,
    const std::vector<Xyz>& support,
    float radius, int k)
{
    const int Nq = static_cast<int>(query.size());
    const int Ns = static_cast<int>(support.size());
    std::vector<int64_t> out(static_cast<size_t>(Nq) * k, int64_t(-1));
    if (Nq == 0 || Ns == 0 || radius <= 0.f) return out;

    const float r2  = radius * radius;
    const float inv = 1.f / radius;
    auto cell = [&](float v) { return int64_t(std::floor(v * inv)); };
    auto key  = [](int64_t cx, int64_t cy, int64_t cz) -> int64_t {
        auto off = [](int64_t c) { return uint64_t(c + (int64_t(1) << 20)); };
        return (int64_t(off(cx)) << 42) | (int64_t(off(cy)) << 21) | int64_t(off(cz));
    };

    // Bucket size == search radius, so any support point within `radius` of
    // a query point lies in one of the query's own cell's 27 neighbours.
    std::unordered_map<int64_t, std::vector<int>> grid;
    grid.reserve(static_cast<size_t>(Ns) * 2);
    for (int s = 0; s < Ns; ++s)
        grid[key(cell(support[s][0]), cell(support[s][1]), cell(support[s][2]))].push_back(s);

    std::vector<std::pair<float, int>> buf;
    for (int qi = 0; qi < Nq; ++qi) {
        buf.clear();
        const float qx = query[qi][0], qy = query[qi][1], qz = query[qi][2];
        const int64_t cx = cell(qx), cy = cell(qy), cz = cell(qz);
        for (int64_t dx = -1; dx <= 1; ++dx)
        for (int64_t dy = -1; dy <= 1; ++dy)
        for (int64_t dz = -1; dz <= 1; ++dz) {
            auto it = grid.find(key(cx + dx, cy + dy, cz + dz));
            if (it == grid.end()) continue;
            for (int s : it->second) {
                const float ddx = qx - support[s][0];
                const float ddy = qy - support[s][1];
                const float ddz = qz - support[s][2];
                const float d = ddx*ddx + ddy*ddy + ddz*ddz;
                if (d <= r2) buf.push_back({ d, s });
            }
        }
        const int keep = std::min(static_cast<int>(buf.size()), k);
        if (keep > 1) std::partial_sort(buf.begin(), buf.begin() + keep, buf.end());
        for (int ki = 0; ki < keep; ++ki) out[qi * k + ki] = buf[ki].second;
    }
    return out;
}

// ── Ground height (kpurban.data.ground_height port) ───────────────────────────
//
//   1. Cell minima on a `cellM` grid.
//   2. Morphological opening at `windowM` (min-filter then max-filter, same
//      window — removes anything narrower than the window: cars, low walls,
//      vegetation — leaving the actual ground surface).
//   3. Cells the opening still couldn't reach (empty neighbourhood even at
//      window scale) take the value of the nearest surviving cell — a
//      grid-step BFS stand-in for scipy's exact distance_transform_edt,
//      indistinguishable at 1 m raster resolution for a ground estimate.
//   4. 3×3 box smoothing.
//   Both box filters are separable (exact for a square window, not an
//   approximation) and use clamped ("nearest") boundary handling, matching
//   scipy's mode="nearest".
std::vector<float> KPConvClassifier::groundHeight(const std::vector<Xyz>& xyz,
                                                    float cellM, float windowM)
{
    const int n = static_cast<int>(xyz.size());
    std::vector<float> out(n, 0.f);
    if (n == 0) return out;

    float x0 = xyz[0][0], y0 = xyz[0][1];
    for (const auto& p : xyz) { x0 = std::min(x0, p[0]); y0 = std::min(y0, p[1]); }

    std::vector<int> ix(n), iy(n);
    int nx = 1, ny = 1;
    for (int i = 0; i < n; ++i) {
        ix[i] = static_cast<int>(std::floor((xyz[i][0] - x0) / cellM));
        iy[i] = static_cast<int>(std::floor((xyz[i][1] - y0) / cellM));
        nx = std::max(nx, ix[i] + 1);
        ny = std::max(ny, iy[i] + 1);
    }

    const float kInf = std::numeric_limits<float>::infinity();
    std::vector<float> G(static_cast<size_t>(nx) * ny, kInf);
    for (int i = 0; i < n; ++i) {
        float& g = G[static_cast<size_t>(ix[i]) * ny + iy[i]];
        g = std::min(g, xyz[i][2]);
    }

    int w = std::max(3, static_cast<int>(windowM / cellM));
    if (w % 2 == 0) ++w;
    const int rad = w / 2;
    auto clampIdx = [](int v, int lo, int hi) { return std::max(lo, std::min(v, hi)); };

    // Separable box filter, clamped boundary; minOp selects erosion vs dilation.
    auto boxFilter = [&](const std::vector<float>& src, bool minOp) {
        std::vector<float> tmp(src.size()), dst(src.size());
        for (int y = 0; y < ny; ++y)
            for (int x = 0; x < nx; ++x) {
                float best = minOp ? kInf : -kInf;
                for (int dx = -rad; dx <= rad; ++dx) {
                    const int xx = clampIdx(x + dx, 0, nx - 1);
                    const float v = src[static_cast<size_t>(xx) * ny + y];
                    best = minOp ? std::min(best, v) : std::max(best, v);
                }
                tmp[static_cast<size_t>(x) * ny + y] = best;
            }
        for (int x = 0; x < nx; ++x)
            for (int y = 0; y < ny; ++y) {
                float best = minOp ? kInf : -kInf;
                for (int dy = -rad; dy <= rad; ++dy) {
                    const int yy = clampIdx(y + dy, 0, ny - 1);
                    const float v = tmp[static_cast<size_t>(x) * ny + yy];
                    best = minOp ? std::min(best, v) : std::max(best, v);
                }
                dst[static_cast<size_t>(x) * ny + y] = best;
            }
        return dst;
    };

    std::vector<float> Ge = boxFilter(G, /*minOp=*/true);         // erosion
    for (auto& v : Ge) if (std::isinf(v)) v = -kInf;               // don't let holes win the max
    std::vector<float> Gd = boxFilter(Ge, /*minOp=*/false);        // dilation → opening

    bool anyFinite = false, anyBad = false;
    for (float v : Gd) { const bool f = std::isfinite(v); anyFinite |= f; anyBad |= !f; }
    if (!anyFinite) {
        std::fill(Gd.begin(), Gd.end(), 0.f);   // degenerate: no ground info in this tile at all
    } else if (anyBad) {
        std::vector<uint8_t> visited(Gd.size());
        std::deque<int> q;
        for (size_t i = 0; i < Gd.size(); ++i)
            if (std::isfinite(Gd[i])) { visited[i] = 1; q.push_back(static_cast<int>(i)); }
        while (!q.empty()) {
            const int cur = q.front(); q.pop_front();
            const int cx = cur / ny, cy = cur % ny;
            const float v = Gd[cur];
            for (int dx = -1; dx <= 1; ++dx)
            for (int dy = -1; dy <= 1; ++dy) {
                if (dx == 0 && dy == 0) continue;
                const int nxp = cx + dx, nyp = cy + dy;
                if (nxp < 0 || nxp >= nx || nyp < 0 || nyp >= ny) continue;
                const int ni = nxp * ny + nyp;
                if (visited[ni]) continue;
                visited[ni] = 1;
                Gd[ni] = v;
                q.push_back(ni);
            }
        }
    }

    // 3x3 mean smoothing, same separable/clamped-boundary treatment.
    std::vector<float> tmp(Gd.size()), Gs(Gd.size());
    for (int y = 0; y < ny; ++y)
        for (int x = 0; x < nx; ++x) {
            float s = 0.f;
            for (int dx = -1; dx <= 1; ++dx)
                s += Gd[static_cast<size_t>(clampIdx(x + dx, 0, nx - 1)) * ny + y];
            tmp[static_cast<size_t>(x) * ny + y] = s / 3.f;
        }
    for (int x = 0; x < nx; ++x)
        for (int y = 0; y < ny; ++y) {
            float s = 0.f;
            for (int dy = -1; dy <= 1; ++dy)
                s += tmp[static_cast<size_t>(x) * ny + clampIdx(y + dy, 0, ny - 1)];
            Gs[static_cast<size_t>(x) * ny + y] = s / 3.f;
        }

    for (int i = 0; i < n; ++i)
        out[i] = Gs[static_cast<size_t>(ix[i]) * ny + iy[i]];
    return out;
}

// ── Helper: pad / truncate a flat index buffer to exactly `fixed` entries ─────
static std::vector<int64_t> padOrTruncate(std::vector<int> src,
                                           int fixed,
                                           int64_t fillVal = 0)
{
    std::vector<int64_t> out(static_cast<size_t>(fixed), fillVal);
    int n = std::min(static_cast<int>(src.size()), fixed);
    for (int i = 0; i < n; ++i) out[i] = static_cast<int64_t>(src[i]);
    return out;
}

// Pad/truncate a flat (Nq×k) neighbour block to exactly (fixedNq × k).
static std::vector<int64_t> padNeighbours(std::vector<int64_t> src,
                                           int srcNq, int fixedNq, int k)
{
    std::vector<int64_t> out(static_cast<size_t>(fixedNq) * k, int64_t(-1));
    int nq = std::min(srcNq, fixedNq);
    for (int q = 0; q < nq; ++q)
        for (int ki = 0; ki < k; ++ki)
            out[q * k + ki] = src[q * k + ki];
    return out;
}

// Pad/truncate a 1-NN vector to exactly fixedNq entries.
static std::vector<int64_t> padNn(std::vector<int64_t> src,
                                   int fixedNq, int64_t fillVal = 0)
{
    std::vector<int64_t> out(static_cast<size_t>(fixedNq), fillVal);
    int n = std::min(static_cast<int>(src.size()), fixedNq);
    for (int i = 0; i < n; ++i) out[i] = src[i];
    return out;
}

// ── runOneTile ────────────────────────────────────────────────────────────────
//   Runs one ONNX inference pass on `pts` and stores per-point softmax
//   probabilities in `probs`.  Skips silently (empty `probs`) if the tile is
//   too sparse for the hierarchical structure.  Returns false (and sets *err)
//   only on ORT exceptions.

bool KPConvClassifier::runOneTile(const std::vector<TilePt>& pts,
                                   std::vector<float>& probs, QString* err)
{
    probs.clear();
    const int N0 = static_cast<int>(pts.size());
    if (N0 < 16) return true;   // too sparse — skip silently

    // Centre coordinates around the tile mean (matches training normalisation)
    float meanX = 0, meanY = 0, meanZ = 0;
    for (auto& p : pts) { meanX += p.x; meanY += p.y; meanZ += p.z; }
    meanX /= N0; meanY /= N0; meanZ /= N0;

    std::vector<Xyz> xyz0(N0);
    for (int i = 0; i < N0; ++i)
        xyz0[i] = { pts[i].x - meanX, pts[i].y - meanY, pts[i].z - meanZ };

    // Reflectance arrives already normalised with cloud-wide bounds (see
    // startClassification).  It must NOT be re-stretched per tile: a tile of
    // pure asphalt would then look as contrasted as asphalt next to a lawn.
    std::vector<float> refl(N0);
    for (int i = 0; i < N0; ++i) refl[i] = pts[i].reflectance;

    // Hierarchical downsampling
    auto ds1_idx = voxelDownsample(xyz0, VS1, N1);
    const int n1 = static_cast<int>(ds1_idx.size());
    std::vector<Xyz> xyz1(n1);
    for (int i = 0; i < n1; ++i) xyz1[i] = xyz0[ds1_idx[i]];

    auto ds2_idx = voxelDownsample(xyz1, VS2, N2);
    const int n2 = static_cast<int>(ds2_idx.size());
    std::vector<Xyz> xyz2(n2);
    for (int i = 0; i < n2; ++i) xyz2[i] = xyz1[ds2_idx[i]];

    auto ds3_idx = voxelDownsample(xyz2, VS3, N3);
    const int n3 = static_cast<int>(ds3_idx.size());
    std::vector<Xyz> xyz3(n3);
    for (int i = 0; i < n3; ++i) xyz3[i] = xyz2[ds3_idx[i]];

    if (n1 < 2 || n2 < 2 || n3 < 1) return true;   // degenerate tile — skip

    // Encoder neighbour indices
    auto ne1_raw = radiusSearchFlat(xyz1, xyz0, R1, K);
    auto ne2_raw = radiusSearchFlat(xyz2, xyz1, R2, K);
    auto ne3_raw = radiusSearchFlat(xyz3, xyz2, R3, K);

    // Decoder 1-NN indices
    auto nd0_raw = nearestNeighbour(xyz2, xyz3);
    auto nd1_raw = nearestNeighbour(xyz1, xyz2);
    auto nd2_raw = nearestNeighbour(xyz0, xyz1);

    // Pad/truncate fixed-shape tensors
    auto ds1_t = padOrTruncate(ds1_idx, N1, 0);
    auto ds2_t = padOrTruncate(ds2_idx, N2, 0);
    auto ds3_t = padOrTruncate(ds3_idx, N3, 0);

    auto ne1_t = padNeighbours(ne1_raw, n1, N1, K);
    auto ne2_t = padNeighbours(ne2_raw, n2, N2, K);
    auto ne3_t = padNeighbours(ne3_raw, n3, N3, K);

    auto nd0_t = padNn(nd0_raw, N2, 0);
    auto nd1_t = padNn(nd1_raw, N1, 0);
    std::vector<int64_t> nd2_t(nd2_raw);   // dynamic length N0

    // pts tensor [1, N0, 4]
    std::vector<float> ptsData(static_cast<size_t>(N0) * 4);
    for (int i = 0; i < N0; ++i) {
        ptsData[i*4+0] = xyz0[i][0];
        ptsData[i*4+1] = xyz0[i][1];
        ptsData[i*4+2] = xyz0[i][2];
        ptsData[i*4+3] = refl[i];
    }

    try {
        auto& mi = ort_->memInfo;

        auto mkF = [&](std::vector<float>& d,
                       std::initializer_list<int64_t> shape) {
            std::vector<int64_t> s(shape);
            return Ort::Value::CreateTensor<float>(
                mi, d.data(), d.size(), s.data(), s.size());
        };
        auto mkI = [&](std::vector<int64_t>& d,
                       std::initializer_list<int64_t> shape) {
            std::vector<int64_t> s(shape);
            return Ort::Value::CreateTensor<int64_t>(
                mi, d.data(), d.size(), s.data(), s.size());
        };

        std::vector<Ort::Value> inputs;
        inputs.push_back(mkF(ptsData, {1, int64_t(N0), 4}));
        inputs.push_back(mkI(ne1_t,   {1, N1, K}));
        inputs.push_back(mkI(ne2_t,   {1, N2, K}));
        inputs.push_back(mkI(ne3_t,   {1, N3, K}));
        inputs.push_back(mkI(ds1_t,   {1, N1}));
        inputs.push_back(mkI(ds2_t,   {1, N2}));
        inputs.push_back(mkI(ds3_t,   {1, N3}));
        inputs.push_back(mkI(nd0_t,   {1, N2, 1}));
        inputs.push_back(mkI(nd1_t,   {1, N1, 1}));
        inputs.push_back(mkI(nd2_t,   {1, int64_t(N0), 1}));

        static const char* inNames[]  = {
            "pts","ne1","ne2","ne3","ds1","ds2","ds3","nd0","nd1","nd2"
        };
        static const char* outNames[] = { "logits" };

        auto outputs = ort_->session->Run(
            Ort::RunOptions{nullptr},
            inNames,  inputs.data(),  inputs.size(),
            outNames, 1);

        const float* logits = outputs[0].GetTensorData<float>();

        softmaxRows(logits, N0, probs);

    } catch (const Ort::Exception& ex) {
        if (err) *err = QString("ORT run: ") + ex.what();
        return false;
    }

    return true;
}

// ── runOneTileV2 ─────────────────────────────────────────────────────────────
//   V2 mirror of runOneTile(): builds the 18 unbatched, dynamically-shaped
//   tensors kpurban.net.build_batch()/KPFCNN.forward() expect, instead of the
//   fixed-size padded ones V1 needs. `pts` is already the tile's level-0
//   point set (see startClassification's V2 branch — the 0.08 m grid cell
//   representative points, real intensity in `reflectance`); this function
//   only builds levels 1-3 on top of it, exactly like runOneTile() builds
//   ds1/ds2/ds3 on top of its own already-selected voxel barycentres.
bool KPConvClassifier::runOneTileV2(const std::vector<TilePt>& pts,
                                     std::vector<float>& probs, QString* err)
{
    probs.clear();
    const int N0 = static_cast<int>(pts.size());
    if (N0 < 16) return true;   // too sparse — skip silently

    float meanX = 0, meanY = 0, meanZ = 0;
    for (auto& p : pts) { meanX += p.x; meanY += p.y; meanZ += p.z; }
    meanX /= N0; meanY /= N0; meanZ /= N0;

    std::vector<Xyz> xyz0(N0);
    for (int i = 0; i < N0; ++i)
        xyz0[i] = { pts[i].x - meanX, pts[i].y - meanY, pts[i].z - meanZ };

    const V2Contract& c = v2Contract_;
    constexpr int kNoCap = std::numeric_limits<int>::max();

    // Hierarchical downsampling: levels 1-3, "first point per cell" — same
    // rule voxelDownsample already implements for V1, unpadded here.
    auto ds1_idx = voxelDownsample(xyz0, c.levelVoxel[1], kNoCap);
    const int n1 = static_cast<int>(ds1_idx.size());
    std::vector<Xyz> xyz1(n1);
    for (int i = 0; i < n1; ++i) xyz1[i] = xyz0[ds1_idx[i]];

    auto ds2_idx = voxelDownsample(xyz1, c.levelVoxel[2], kNoCap);
    const int n2 = static_cast<int>(ds2_idx.size());
    std::vector<Xyz> xyz2(n2);
    for (int i = 0; i < n2; ++i) xyz2[i] = xyz1[ds2_idx[i]];

    auto ds3_idx = voxelDownsample(xyz2, c.levelVoxel[3], kNoCap);
    const int n3 = static_cast<int>(ds3_idx.size());
    std::vector<Xyz> xyz3(n3);
    for (int i = 0; i < n3; ++i) xyz3[i] = xyz2[ds3_idx[i]];

    if (n1 < 2 || n2 < 2 || n3 < 1) return true;   // degenerate tile — skip

    // Same-level neighbours (always include the point itself, distance 0).
    auto self0 = radiusSearchGrid(xyz0, xyz0, c.levelRadius[0], c.kSelf[0]);
    auto self1 = radiusSearchGrid(xyz1, xyz1, c.levelRadius[1], c.kSelf[1]);
    auto self2 = radiusSearchGrid(xyz2, xyz2, c.levelRadius[2], c.kSelf[2]);
    auto self3 = radiusSearchGrid(xyz3, xyz3, c.levelRadius[3], c.kSelf[3]);

    // Strided-conv neighbours: level l points searching the finer level l-1,
    // at level l's OWN radius (not level l-1's) — matches net.py build_batch.
    auto down1 = radiusSearchGrid(xyz1, xyz0, c.levelRadius[1], c.kDown);
    auto down2 = radiusSearchGrid(xyz2, xyz1, c.levelRadius[2], c.kDown);
    auto down3 = radiusSearchGrid(xyz3, xyz2, c.levelRadius[3], c.kDown);

    // Upsampling: nearest coarser-level point for each finer-level point.
    auto up1 = nearestNeighbour(xyz0, xyz1);
    auto up2 = nearestNeighbour(xyz1, xyz2);
    auto up3 = nearestNeighbour(xyz2, xyz3);

    // Pooling shortcut: the same downsample indices used to build the level.
    std::vector<int64_t> pool1(ds1_idx.begin(), ds1_idx.end());
    std::vector<int64_t> pool2(ds2_idx.begin(), ds2_idx.end());
    std::vector<int64_t> pool3(ds3_idx.begin(), ds3_idx.end());

    // Features: [1, normalised intensity, clip(height-above-ground,-3,40)/10]
    auto groundZ = groundHeight(xyz0);
    std::vector<float> feats(static_cast<size_t>(N0) * 3);
    for (int i = 0; i < N0; ++i) {
        const float hag = std::clamp(xyz0[i][2] - groundZ[i], -3.f, 40.f);
        feats[i * 3 + 0] = 1.f;
        feats[i * 3 + 1] = pts[i].reflectance;   // normalised intensity
        feats[i * 3 + 2] = hag / 10.f;
    }

    auto flatten = [](const std::vector<Xyz>& src) {
        std::vector<float> dst(src.size() * 3);
        for (size_t i = 0; i < src.size(); ++i) {
            dst[i * 3 + 0] = src[i][0];
            dst[i * 3 + 1] = src[i][1];
            dst[i * 3 + 2] = src[i][2];
        }
        return dst;
    };
    std::vector<float> xyz0Flat = flatten(xyz0), xyz1Flat = flatten(xyz1),
                        xyz2Flat = flatten(xyz2), xyz3Flat = flatten(xyz3);

    try {
        auto& mi = ort_->memInfo;
        auto mkF = [&](std::vector<float>& d, std::initializer_list<int64_t> shape) {
            std::vector<int64_t> s(shape);
            return Ort::Value::CreateTensor<float>(mi, d.data(), d.size(), s.data(), s.size());
        };
        auto mkI = [&](std::vector<int64_t>& d, std::initializer_list<int64_t> shape) {
            std::vector<int64_t> s(shape);
            return Ort::Value::CreateTensor<int64_t>(mi, d.data(), d.size(), s.data(), s.size());
        };

        // Build every tensor by its canonical name, then assemble the Run()
        // argument list in the graph's OWN input order (inNames_, read from
        // the model in initOrt()) — robust to a future exporter reordering
        // inputs, since ORT matches inputs by name, not position.
        std::unordered_map<std::string, Ort::Value> tensors;
        tensors.emplace("feats", mkF(feats,     { N0, 3 }));
        tensors.emplace("xyz0",  mkF(xyz0Flat,  { N0, 3 }));
        tensors.emplace("xyz1",  mkF(xyz1Flat,  { n1, 3 }));
        tensors.emplace("xyz2",  mkF(xyz2Flat,  { n2, 3 }));
        tensors.emplace("xyz3",  mkF(xyz3Flat,  { n3, 3 }));
        tensors.emplace("self0", mkI(self0,     { N0, c.kSelf[0] }));
        tensors.emplace("self1", mkI(self1,     { n1, c.kSelf[1] }));
        tensors.emplace("self2", mkI(self2,     { n2, c.kSelf[2] }));
        tensors.emplace("self3", mkI(self3,     { n3, c.kSelf[3] }));
        tensors.emplace("down1", mkI(down1,     { n1, c.kDown }));
        tensors.emplace("down2", mkI(down2,     { n2, c.kDown }));
        tensors.emplace("down3", mkI(down3,     { n3, c.kDown }));
        tensors.emplace("up1",   mkI(up1,       { N0, 1 }));
        tensors.emplace("up2",   mkI(up2,       { n1, 1 }));
        tensors.emplace("up3",   mkI(up3,       { n2, 1 }));
        tensors.emplace("pool1", mkI(pool1,     { n1 }));
        tensors.emplace("pool2", mkI(pool2,     { n2 }));
        tensors.emplace("pool3", mkI(pool3,     { n3 }));

        std::vector<const char*> inNamesC;
        std::vector<Ort::Value>  inputs;
        inNamesC.reserve(inNames_.size());
        inputs.reserve(inNames_.size());
        for (const auto& name : inNames_) {
            auto it = tensors.find(name);
            if (it == tensors.end()) {
                if (err) *err = QString("ORT v2: input inatteso nel grafo: %1")
                                     .arg(QString::fromStdString(name));
                return false;
            }
            inNamesC.push_back(it->first.c_str());
            inputs.push_back(std::move(it->second));
        }
        const char* outNamesC[] = { outName_.c_str() };

        auto outputs = ort_->session->Run(
            Ort::RunOptions{nullptr},
            inNamesC.data(), inputs.data(), inputs.size(),
            outNamesC, 1);

        const float* logits = outputs[0].GetTensorData<float>();

        softmaxRows(logits, N0, probs);

    } catch (const Ort::Exception& ex) {
        if (err) *err = QString("ORT run: ") + ex.what();
        return false;
    }

    return true;
}

// ── startClassification ───────────────────────────────────────────────────────
//
//   Strategy:
//     1. Pre-filter OOC nodes whose AABB intersects the extended search radius
//        (queryRadius + tileRadius).
//     2. One pass over their points: bin every point within the extended radius
//        into a voxel grid of size `spacing` anchored at the click, accumulating
//        position / reflectance sums.  Voxels are numbered in order of first
//        appearance; since nodes are visited root first, that order is
//        spatially spread, which runOneTile's fixed-size pooling levels rely on
//        (voxelDownsample keeps the first N1/N2/N3 voxels it meets).
//     3. Place a tile centre in every cell of a regular 3-D grid (side
//        TILE_STRIDE_RATIO · tileRadius) that holds an in-radius voxel —
//        empty cells get none. Every point to classify stays within
//        tileRadius of at least one tile centre.
//     4. For each tile: feed the voxel barycentres within tileRadius to the model
//        and add the softmax output, weighted by closeness to the tile centre,
//        to the votes of every voxel that has points inside the query radius.
//     5. Second pass over the nodes: every point within the query radius takes
//        the argmax class of its voxel; emit classificationComplete().

void KPConvClassifier::startClassification(float cx, float cy, float cz,
                                            float radius, float spacing,
                                            float tileRadius)
{
    if (running_) return;

    QString initErr;
    if (!initOrt(&initErr)) {
        emit classificationFailed(initErr);
        return;
    }

    running_ = true;

    QThreadPool::globalInstance()->start([this, cx, cy, cz, radius, spacing, tileRadius] {

        const bool  isV2   = modelKind_ == ModelKind::V2;
        const float stride = (isV2 ? V2_TILE_STRIDE_RATIO : TILE_STRIDE_RATIO) * tileRadius;

        auto fail = [this](const QString& msg) {
            running_ = false;
            emit classificationFailed(msg);
        };

        // 0. Cloud-wide bounds: RGB-red (V1's proxy, and V2's fallback)
        //    always; real LiDAR intensity too when the source carries it
        //    (OocCloud + attribute stream) — computed in the same
        //    out-of-core pass (see CloudStats), so a pure V1 workflow pays
        //    nothing extra for it.
        if (!reflReady_) {
            const CloudStats st = statsPath_.isEmpty()
                ? CloudStats::compute(*cloud_)
                : CloudStats::loadOrCompute(*cloud_, statsPath_);
            if (st.valid()) {
                reflLo_ = st.quantile(CloudStats::R, 0.01) / 255.f;
                reflHi_ = st.quantile(CloudStats::R, 0.99) / 255.f;
                if (st.hasIntensity) {
                    hasRealIntensity_ = true;
                    intensityLo_ = static_cast<float>(st.intensityQuantile(0.01));
                    intensityHi_ = static_cast<float>(st.intensityQuantile(0.99));
                }
            }
            reflReady_ = true;
        }
        const float reflLo    = reflLo_;
        const float reflRange = std::max(reflHi_ - reflLo_, 1e-6f);

        const OocCloud*  ooc = dynamic_cast<const OocCloud*>(cloud_);
        const bool useRealIntensity = modelKind_ == ModelKind::V2 && hasRealIntensity_ && ooc;
        if (modelKind_ == ModelKind::V2 && !useRealIntensity) {
            qWarning() << "KPConv v2: nessuna intensità LiDAR reale disponibile per questa "
                          "nuvola (formato senza stream di attributi, o file senza campo "
                          "Intensity) — uso il canale rosso come proxy, come v1. "
                          "L'accuratezza potrebbe risentirne.";
        }

        // Extra context radius V2 needs around each tile — for a correct
        // ground estimate and correct neighbours at the tile's edge — that
        // never itself receives votes (see the tile loop). Zero for V1.
        // recommendedBufferM (8 m) is calibrated for classify_large.py's
        // 50 m production tiles; added whole to a small interactive
        // tileRadius it would balloon the gather sphere's volume by tens of
        // × (radius+8)³/radius³, so V2_CONTEXT_M is used instead.
        const float extraCtx = isV2
            ? std::min({ v2Contract_.recommendedBufferM, V2_CONTEXT_M, tileRadius })
            : 0.f;

        // 1. Pre-filter candidate nodes (AABB vs extended sphere)
        const float searchR  = radius + tileRadius + extraCtx;
        const float searchR2 = searchR * searchR;
        const float r2       = radius * radius;
        std::vector<int> candidateNodes;
        for (int ni = 0; ni < cloud_->nodeCount(); ++ni) {
            const NodeDesc& nd = cloud_->node(ni);
            float d2 = 0.f;
            const float cp[3] = { cx, cy, cz };
            for (int ax = 0; ax < 3; ++ax) {
                float v = cp[ax];
                if      (v < nd.bmin[ax]) d2 += (nd.bmin[ax]-v)*(nd.bmin[ax]-v);
                else if (v > nd.bmax[ax]) d2 += (nd.bmax[ax]-v)*(nd.bmax[ax]-v);
            }
            if (d2 <= searchR2) candidateNodes.push_back(ni);
        }

        // Calls fn(nodeIdx, localIdx, point) for every point of the candidate
        // nodes within `maxR2` of the click.
        auto forEachPoint = [&](float maxR2, auto&& fn) {
            std::vector<Point3f> buf;
            for (int ni : candidateNodes) {
                const Point3f* view = cloud_->nodeDataView(ni);
                if (!view) {
                    if (!cloud_->loadNodeData(ni, buf)) continue;
                    view = buf.data();
                }
                const uint32_t cnt = cloud_->node(ni).pointCount;
                for (uint32_t pi = 0; pi < cnt; ++pi) {
                    const Point3f& p = view[pi];
                    float dx = p.x - cx, dy = p.y - cy, dz = p.z - cz;
                    if (dx*dx + dy*dy + dz*dz <= maxR2) fn(ni, pi, p);
                }
            }
        };

        // Voxel key relative to the click: 21 bits per axis, offset 2^20.
        // |coord - c| ≤ searchR and spacing ≥ 1 cm keep indices far inside range.
        // V2's grid size is fixed by the model's calibration (input_grid_m in
        // its contract, not a free parameter), so `spacing` is ignored then.
        const float effSpacing = modelKind_ == ModelKind::V2 ? v2Contract_.levelVoxel[0] : spacing;
        const float inv = 1.f / effSpacing;
        auto voxelKey = [&](float x, float y, float z) -> uint64_t {
            auto q = [&](float v) {
                return uint64_t(int64_t(std::floor(v * inv)) + (int64_t(1) << 20));
            };
            return (q(x - cx) << 42) | (q(y - cy) << 21) | q(z - cz);
        };

        // 2. Voxel grid. V1: barycentre (mean position/reflectance) of every
        //    point in the cell. V2: the FIRST raw point encountered, real
        //    (or fallback) intensity — the model was trained on an actual
        //    grid-sampled point, not an average (see runOneTileV2's doc
        //    comment). Either way `inRadius` means "at least one point of
        //    this cell is within `radius`", independent of which point(s)
        //    contribute to the representative position.
        struct Voxel {
            double   sx = 0, sy = 0, sz = 0, sr = 0;   // V1: sums
            uint32_t n  = 0;
            bool     inRadius = false;
            float    fx = 0, fy = 0, fz = 0, fIntensity = 0;   // V2: first point
            bool     hasFirst = false;
        };
        std::unordered_map<uint64_t, uint32_t> voxelOf;
        std::vector<Voxel> voxels;
        bool tooMany = false;

        if (modelKind_ == ModelKind::V2) {
            std::vector<Point3f> buf;
            std::vector<uint8_t> attrBuf;
            // Resolved once (see AttrDecoder), not once per voxel.
            const AttrDecoder intensityOf = useRealIntensity
                ? makeAttrDecoder(*ooc, AttrField::Intensity) : AttrDecoder{};
            for (int ni : candidateNodes) {
                if (tooMany) break;
                const Point3f* view = cloud_->nodeDataView(ni);
                if (!view) {
                    if (!cloud_->loadNodeData(ni, buf)) continue;
                    view = buf.data();
                }
                OocAttrRecords attrs;   // fixed stride, or per-source runs (merged file)
                if (useRealIntensity) {
                    const uint8_t* block = ooc->nodeAttrView(ni);
                    if (!block && ooc->loadNodeAttr(ni, attrBuf)) block = attrBuf.data();
                    if (block) attrs = ooc->attrRecords(ni, block);
                }
                const uint32_t cnt    = cloud_->node(ni).pointCount;
                for (uint32_t pi = 0; pi < cnt; ++pi) {
                    const Point3f& p = view[pi];
                    const float dx = p.x - cx, dy = p.y - cy, dz = p.z - cz;
                    if (dx*dx + dy*dy + dz*dz > searchR2) continue;
                    auto [it, isNew] = voxelOf.try_emplace(voxelKey(p.x, p.y, p.z),
                                                           uint32_t(voxels.size()));
                    if (isNew) {
                        if (voxels.size() >= MAX_VOXELS) { tooMany = true; break; }
                        voxels.emplace_back();
                    }
                    Voxel& v = voxels[it->second];
                    if (!v.hasFirst) {
                        v.fx = dx; v.fy = dy; v.fz = dz;
                        const double raw = attrs.valid()
                            ? intensityOf(attrs[pi])
                            : double(p.r) / 255.0;
                        const double lo = useRealIntensity ? intensityLo_ : reflLo_;
                        const double hi = useRealIntensity ? intensityHi_ : reflHi_;
                        v.fIntensity = std::clamp(float((raw - lo) / std::max(hi - lo, 1e-6)), 0.f, 1.f);
                        v.hasFirst = true;
                    }
                    ++v.n;
                    if (dx*dx + dy*dy + dz*dz <= r2) v.inRadius = true;
                }
            }
        } else {
            forEachPoint(searchR2, [&](int, uint32_t, const Point3f& p) {
                if (tooMany) return;
                auto [it, isNew] = voxelOf.try_emplace(voxelKey(p.x, p.y, p.z),
                                                       uint32_t(voxels.size()));
                if (isNew) {
                    if (voxels.size() >= MAX_VOXELS) { tooMany = true; return; }
                    voxels.emplace_back();
                }
                Voxel& v = voxels[it->second];
                const float dx = p.x - cx, dy = p.y - cy, dz = p.z - cz;
                v.sx += dx; v.sy += dy; v.sz += dz;
                v.sr += p.r / 255.0;
                ++v.n;
                if (dx*dx + dy*dy + dz*dz <= r2) v.inRadius = true;
            });
        }
        if (tooMany) {
            fail(QString("Troppi voxel (> %1 M): aumenta la spaziatura o riduci il raggio.")
                     .arg(MAX_VOXELS / 1'000'000));
            return;
        }

        // Barycentres (relative to the click), vote slots for in-radius voxels,
        // and coarse buckets of side stride for per-tile lookup.
        const size_t nVox = voxels.size();
        std::vector<Xyz>     bary(nVox);
        std::vector<float>   baryRefl(nVox);
        std::vector<int32_t> slot(nVox, -1);
        int32_t nSlots = 0;
        auto bucketKey = [](int bx, int by, int bz) -> uint64_t {
            return (uint64_t(uint32_t(bx + (1 << 20))) << 42)
                 | (uint64_t(uint32_t(by + (1 << 20))) << 21)
                 |  uint64_t(uint32_t(bz + (1 << 20)));
        };
        auto bucketCoord = [stride](float v) { return int(std::floor(v / stride)); };
        std::unordered_map<uint64_t, std::vector<uint32_t>> buckets;
        for (size_t i = 0; i < nVox; ++i) {
            const Voxel& v = voxels[i];
            if (modelKind_ == ModelKind::V2) {
                bary[i]     = { v.fx, v.fy, v.fz };
                baryRefl[i] = v.fIntensity;
            } else {
                bary[i]     = { float(v.sx / v.n), float(v.sy / v.n), float(v.sz / v.n) };
                baryRefl[i] = std::clamp((float(v.sr / v.n) - reflLo) / reflRange, 0.f, 1.f);
            }
            if (v.inRadius) slot[i] = nSlots++;
            buckets[bucketKey(bucketCoord(bary[i][0]),
                              bucketCoord(bary[i][1]),
                              bucketCoord(bary[i][2]))].push_back(uint32_t(i));
        }
        voxels = {};   // sums no longer needed

        // 3. Tile centres: the centre of every stride bucket holding at least
        //    one in-radius voxel. A full 3-D grid over the query sphere put
        //    most centres in empty space (air above the ground, below it):
        //    harmless for V1 if nothing was within tileRadius, but V2's
        //    gather radius is 2× tileRadius, so such a tile still ran the
        //    model on context points none of which could vote. Every
        //    in-radius voxel lies in a voting bucket, within
        //    stride·√3/2 ≈ 0.58·tileRadius of its centre, so coverage is
        //    unchanged. Sorted keys keep the tile order deterministic.
        //    V2 (see V2_TILE_STRIDE_RATIO) centres each tile on the mean of
        //    its bucket's voxels instead, skipping sparse buckets — which
        //    no longer guarantees coverage, hence the repair pass below.
        std::vector<uint64_t> tileKeys;
        for (const auto& [key, members] : buckets) {
            for (uint32_t vi : members)
                if (slot[vi] >= 0) { tileKeys.push_back(key); break; }
        }
        std::sort(tileKeys.begin(), tileKeys.end());
        bool anyDense = false;
        for (uint64_t key : tileKeys)
            anyDense |= buckets[key].size() >= size_t(V2_MIN_TILE_POINTS);
        std::vector<Xyz> tileCenters;
        tileCenters.reserve(tileKeys.size());
        for (uint64_t key : tileKeys) {
            if (isV2) {
                const std::vector<uint32_t>& members = buckets[key];
                if (anyDense && members.size() < size_t(V2_MIN_TILE_POINTS)) continue;
                double sx = 0, sy = 0, sz = 0;
                for (uint32_t vi : members) { sx += bary[vi][0]; sy += bary[vi][1]; sz += bary[vi][2]; }
                const double n = double(members.size());
                tileCenters.push_back({ float(sx / n), float(sy / n), float(sz / n) });
            } else {
                auto centre = [&](int shift) {
                    const int b = int((key >> shift) & 0x1FFFFF) - (1 << 20);
                    return (b + 0.5f) * stride;
                };
                tileCenters.push_back({ centre(42), centre(21), centre(0) });
            }
        }

        // Coverage repair: a voting voxel no tile core reaches (a centroid
        // pulled to its cell's far side, a skipped sparse cell) gets a tile
        // centred on itself, which also covers its uncovered neighbours.
        // A no-op for V1's cell-centre grid.
        {
            const int   reachCore = int(std::ceil(tileRadius / stride));
            const float coreR2    = tileRadius * tileRadius;
            std::unordered_map<uint64_t, std::vector<uint32_t>> centreBuckets;
            auto addCentre = [&](uint32_t ci) {
                const Xyz& c = tileCenters[ci];
                centreBuckets[bucketKey(bucketCoord(c[0]), bucketCoord(c[1]),
                                        bucketCoord(c[2]))].push_back(ci);
            };
            for (uint32_t ci = 0; ci < tileCenters.size(); ++ci) addCentre(ci);
            int repaired = 0;
            for (size_t i = 0; i < nVox; ++i) {
                if (slot[i] < 0) continue;
                const Xyz& p = bary[i];
                const int bx0 = bucketCoord(p[0]), by0 = bucketCoord(p[1]), bz0 = bucketCoord(p[2]);
                bool covered = false;
                for (int bx = bx0 - reachCore; bx <= bx0 + reachCore && !covered; ++bx)
                for (int by = by0 - reachCore; by <= by0 + reachCore && !covered; ++by)
                for (int bz = bz0 - reachCore; bz <= bz0 + reachCore && !covered; ++bz) {
                    auto it = centreBuckets.find(bucketKey(bx, by, bz));
                    if (it == centreBuckets.end()) continue;
                    for (uint32_t ci : it->second) {
                        const Xyz& c = tileCenters[ci];
                        const float dx = p[0] - c[0], dy = p[1] - c[1], dz = p[2] - c[2];
                        if (dx*dx + dy*dy + dz*dz <= coreR2) { covered = true; break; }
                    }
                }
                if (!covered) {
                    tileCenters.push_back(p);
                    addCentre(uint32_t(tileCenters.size() - 1));
                    ++repaired;
                }
            }
            if (repaired > 0)
                qDebug() << "KPConv:" << tileCenters.size() - repaired << "tiles +"
                         << repaired << "di copertura";
        }

        if (tileCenters.empty()) {
            fail("Nessun tile generato — nessun punto entro il raggio.");
            return;
        }

        // 4. Per-tile inference, votes accumulated per voxel.
        //    V2 gathers a wider "gather" radius (tileRadius + extraCtx) for
        //    context — ground estimate, correct neighbours at the edge —
        //    but only points within the plain `tileRadius` "core" ever
        //    receive votes (rCore2 check below). extraCtx is 0 for V1, so
        //    gather == core and that check is always true there: no V1
        //    behaviour change.
        std::vector<float> votes(static_cast<size_t>(nSlots) * NUM_CLASSES, 0.f);
        const int total = static_cast<int>(tileCenters.size());
        const float gatherR  = tileRadius + extraCtx;
        const int   reach    = int(std::ceil(gatherR / stride));
        const float rGather2 = gatherR * gatherR;
        const float rCore2   = tileRadius * tileRadius;
        std::atomic<int>  nextTile{0};
        std::atomic<int>  done{0};
        std::atomic<bool> failed{false};
        std::mutex        votesMutex;   // guards `votes` and `firstErr`
        QString           firstErr;
        const auto tStart = std::chrono::steady_clock::now();

        // One worker: pulls tile indices until none are left. Every worker
        // owns its scratch buffers; the shared state is `votes` (under the
        // mutex) and the atomics above. ORT's Session::Run() is thread-safe,
        // and tiles are independent — the per-tile cost is dominated by the
        // model's small, gather-heavy ops that scale poorly across intra-op
        // threads, so N single-threaded sessions' worth of concurrent tiles
        // beats one tile at a time on N intra-op threads (see initOrt()).
        auto worker = [&] {
            std::vector<uint32_t> ids;
            std::vector<TilePt>   pts;
            std::vector<float>    probs;
            for (;;) {
                const int ti = nextTile.fetch_add(1);
                if (ti >= total || failed.load(std::memory_order_relaxed)) return;
                const Xyz& tc = tileCenters[ti];

                ids.clear();
                const int bx0 = bucketCoord(tc[0]), by0 = bucketCoord(tc[1]), bz0 = bucketCoord(tc[2]);
                for (int bx = bx0 - reach; bx <= bx0 + reach; ++bx)
                for (int by = by0 - reach; by <= by0 + reach; ++by)
                for (int bz = bz0 - reach; bz <= bz0 + reach; ++bz) {
                    auto it = buckets.find(bucketKey(bx, by, bz));
                    if (it == buckets.end()) continue;
                    for (uint32_t vi : it->second) {
                        float dx = bary[vi][0] - tc[0];
                        float dy = bary[vi][1] - tc[1];
                        float dz = bary[vi][2] - tc[2];
                        if (dx*dx + dy*dy + dz*dz <= rGather2) ids.push_back(vi);
                    }
                }
                // Restore first-appearance order (see step 2).
                std::sort(ids.begin(), ids.end());

                // V2 has no fixed pooling sizes to bound cost the way V1's
                // N1/N2/N3 do: a dense cloud (or a generous tileRadius) can
                // otherwise feed the model far more points than it was
                // calibrated/validated around. Thin down to regionPointsCap
                // with a uniform stride pick — trusting the same
                // spatially-spread ordering V1 already relies on for its own
                // truncation (see step 2's comment).
                if (modelKind_ == ModelKind::V2 &&
                    static_cast<int>(ids.size()) > v2Contract_.regionPointsCap) {
                    std::vector<uint32_t> thinned;
                    thinned.reserve(v2Contract_.regionPointsCap);
                    const double step = double(ids.size()) / v2Contract_.regionPointsCap;
                    for (int i = 0; i < v2Contract_.regionPointsCap; ++i)
                        thinned.push_back(ids[static_cast<size_t>(i * step)]);
                    ids.swap(thinned);
                }

                if (ids.size() >= 16) {
                    pts.clear();
                    pts.reserve(ids.size());
                    for (uint32_t vi : ids)
                        pts.push_back({ bary[vi][0], bary[vi][1], bary[vi][2], baryRefl[vi] });

                    QString tileErr;
                    const bool ok = modelKind_ == ModelKind::V2
                        ? runOneTileV2(pts, probs, &tileErr)
                        : runOneTile(pts, probs, &tileErr);
                    if (!ok) {
                        // Fatal ORT error — abort the whole classification
                        std::lock_guard<std::mutex> lk(votesMutex);
                        if (!failed.exchange(true)) firstErr = tileErr;
                        return;
                    }

                    if (!probs.empty()) {
                        std::lock_guard<std::mutex> lk(votesMutex);
                        for (size_t k = 0; k < ids.size(); ++k) {
                            float dx = pts[k].x - tc[0], dy = pts[k].y - tc[1], dz = pts[k].z - tc[2];
                            const float d2 = dx*dx + dy*dy + dz*dz;
                            if (d2 > rCore2) continue;   // buffer-only context point — never votes
                            const int32_t s = slot[ids[k]];
                            if (s < 0) continue;
                            const float w = std::max(0.1f, 1.f - std::sqrt(d2) / tileRadius);
                            const float* p = probs.data() + k * NUM_CLASSES;
                            float*       v = votes.data() + size_t(s) * NUM_CLASSES;
                            for (int c = 0; c < NUM_CLASSES; ++c) v[c] += w * p[c];
                        }
                    }
                }

                const int d = done.fetch_add(1) + 1;
                const double elapsed = std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - tStart).count();
                // Wall-clock rate already accounts for the concurrency.
                emit classificationProgress(d, total, elapsed / d * (total - d));
            }
        };

        {
            const int nWorkers = std::max(1, std::min(total, QThread::idealThreadCount()));
            std::vector<std::thread> pool;
            pool.reserve(nWorkers - 1);
            for (int i = 1; i < nWorkers; ++i) pool.emplace_back(worker);
            worker();
            for (auto& t : pool) t.join();
        }
        if (failed) { fail(firstErr); return; }

        // Final class per voxel slot (-1 = never covered by a usable tile)
        std::vector<int8_t> label(nSlots, -1);
        for (int32_t s = 0; s < nSlots; ++s) {
            const float* v = votes.data() + size_t(s) * NUM_CLASSES;
            const float* best = std::max_element(v, v + NUM_CLASSES);
            if (*best > 0.f) label[s] = static_cast<int8_t>(best - v);
        }
        votes = {};
        buckets.clear();

        // 5. Every raw point within the radius inherits its voxel's class
        std::vector<SelectionResult> perClass(NUM_CLASSES);
        forEachPoint(r2, [&](int ni, uint32_t pi, const Point3f& p) {
            auto it = voxelOf.find(voxelKey(p.x, p.y, p.z));
            if (it == voxelOf.end()) return;
            const int32_t s = slot[it->second];
            if (s < 0 || label[s] < 0) return;
            auto& sr = perClass[label[s]];
            sr.byNode[ni].push_back(pi);
            ++sr.totalSelected;
        });

        running_ = false;
        emit classificationComplete(std::move(perClass));
    });
}
