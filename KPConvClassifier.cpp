#include "KPConvClassifier.h"
#include <onnxruntime_cxx_api.h>
#include <QtConcurrent/QtConcurrent>
#include <QFuture>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <random>
#include <unordered_map>

// ── ONNX Runtime model fixed dimensions ──────────────────────────────────────
static constexpr int N1 = 128;
static constexpr int N2 = 32;
static constexpr int N3 = 8;
static constexpr int K  = 16;   // max neighbours per query point

// ── Voxel sizes / search radii (from training config) ────────────────────────
static constexpr float VS1 = 0.20f, VS2 = 0.40f, VS3 = 0.80f;
static constexpr float R1  = 0.50f, R2  = 1.00f, R3  = 2.00f;

// ── Tiled inference parameters (match training sphere_radius = 6 m) ───────────
//   Every point in the query sphere is guaranteed to fall within R_TILE of at
//   least one tile centre when TILE_STRIDE ≤ R_TILE / sqrt(3) ≈ 3.46 m.
static constexpr float R_TILE         = 6.0f;    // sphere radius per tile (= training sphere_radius)
static constexpr float TILE_STRIDE    = 4.0f;    // grid spacing between tile centres
static constexpr int   N0_COLLECT_CAP = 500'000; // hard cap on raw points collected per tile
// Input voxel size used before feeding points to the model.
// Training used random subsampling to 8192 pts → inter-point distance ≈ 0.10-0.20 m.
// Downsampling at VS_INPUT ensures the KPConv radius-search finds spatially diverse
// neighbours (not a cluster of near-coincident points), matching the training distribution.
static constexpr float VS_INPUT = 0.10f;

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
        "cars", "natural"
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
    };
    if (c < 0 || c >= NUM_CLASSES) { r = g = b = 200; return; }
    r = lut[c][0]; g = lut[c][1]; b = lut[c][2];
}

// ── Constructor / destructor ──────────────────────────────────────────────────

KPConvClassifier::KPConvClassifier(OocCloud* cloud, QObject* parent)
    : QObject(parent), cloud_(cloud)
{}

void KPConvClassifier::setModelPath(const QString& path)
{
    if (path == modelPath_) return;
    modelPath_ = path;
    ort_.reset();   // force re-init with new model on next call
}

KPConvClassifier::~KPConvClassifier() = default;

// ── ORT lazy init ─────────────────────────────────────────────────────────────

bool KPConvClassifier::initOrt(QString* err)
{
    if (ort_ && ort_->session) return true;

    try {
        ort_ = std::make_unique<OrtState>();
        Ort::SessionOptions opts;
        opts.SetIntraOpNumThreads(4);
        opts.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
        ort_->session = std::make_unique<Ort::Session>(
            ort_->env,
            modelPath_.toStdString().c_str(),
            opts);
    } catch (const Ort::Exception& ex) {
        if (err) *err = QString("ORT init: ") + ex.what();
        ort_.reset();
        return false;
    }
    return true;
}

// ── collectSphere ─────────────────────────────────────────────────────────────
//   Gathers points from the pre-filtered `candidateNodes` that fall within
//   `radius` of (cx,cy,cz).  Stops early once N0_COLLECT_CAP is reached so
//   that a single tile never blows up RAM.  Nodes are visited in index order
//   (octree root first = coarser LOD first), which gives a representative
//   spatial sample when the cap is hit.

void KPConvClassifier::collectSphere(float cx, float cy, float cz, float radius,
                                     const std::vector<int>& candidateNodes,
                                     std::vector<CollectedPt>& out) const
{
    const float r2 = radius * radius;

    for (int ni : candidateNodes) {
        const NodeDesc& nd = cloud_->node(ni);

        // AABB vs sphere: skip if the closest point on the AABB is outside radius
        float d2 = 0.f;
        const float cp[3] = { cx, cy, cz };
        for (int ax = 0; ax < 3; ++ax) {
            float v = cp[ax];
            if      (v < nd.bmin[ax]) d2 += (nd.bmin[ax]-v)*(nd.bmin[ax]-v);
            else if (v > nd.bmax[ax]) d2 += (nd.bmax[ax]-v)*(nd.bmax[ax]-v);
        }
        if (d2 > r2) continue;

        std::vector<Point3f> buf;
        const Point3f* view = cloud_->nodeDataView(ni);
        if (!view) {
            if (!cloud_->loadNodeData(ni, buf)) continue;
            view = buf.data();
        }
        const uint32_t cnt = nd.pointCount;

        for (uint32_t pi = 0; pi < cnt; ++pi) {
            const Point3f& p = view[pi];
            float dx = p.x - cx, dy = p.y - cy, dz = p.z - cz;
            if (dx*dx + dy*dy + dz*dz > r2) continue;
            float refl = p.r / 255.f;
            out.push_back({ p.x, p.y, p.z, refl, ni, pi });
            if (static_cast<int>(out.size()) >= N0_COLLECT_CAP) return;
        }
    }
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

    for (int q = 0; q < Nq; ++q) {
        float best = 1e30f;
        int   bIdx = 0;
        for (int s = 0; s < Ns; ++s) {
            float dx = query[q][0] - support[s][0];
            float dy = query[q][1] - support[s][1];
            float dz = query[q][2] - support[s][2];
            float d  = dx*dx + dy*dy + dz*dz;
            if (d < best) { best = d; bIdx = s; }
        }
        out[q] = bIdx;
    }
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
//   Runs one ONNX inference pass on `pts` and stores per-point predictions in
//   `pred`.  Skips silently if the tile is too sparse for the hierarchical
//   structure.  Returns false (and sets *err) only on ORT exceptions.

bool KPConvClassifier::runOneTile(const std::vector<CollectedPt>& pts,
                                   PredMap& pred, QString* err)
{
    const int N0 = static_cast<int>(pts.size());
    if (N0 < 16) return true;   // too sparse — skip silently

    // Centre coordinates around the tile mean (matches training normalisation)
    float meanX = 0, meanY = 0, meanZ = 0;
    for (auto& p : pts) { meanX += p.x; meanY += p.y; meanZ += p.z; }
    meanX /= N0; meanY /= N0; meanZ /= N0;

    std::vector<Xyz> xyz0(N0);
    for (int i = 0; i < N0; ++i)
        xyz0[i] = { pts[i].x - meanX, pts[i].y - meanY, pts[i].z - meanZ };

    // Normalise reflectance to [0,1] with 1-/99-percentile clip
    std::vector<float> refl(N0);
    for (int i = 0; i < N0; ++i) refl[i] = pts[i].reflectance;
    std::vector<float> sortedR = refl;
    std::sort(sortedR.begin(), sortedR.end());
    float lo    = sortedR[static_cast<size_t>(N0 * 0.01f)];
    float hi    = sortedR[static_cast<size_t>(N0 * 0.99f)];
    float range = std::max(hi - lo, 1e-6f);
    for (float& v : refl) v = std::max(0.f, std::min(1.f, (v - lo) / range));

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

        for (int i = 0; i < N0; ++i) {
            const float* row = logits + i * NUM_CLASSES;
            int bestC = 0;
            for (int c = 1; c < NUM_CLASSES; ++c)
                if (row[c] > row[bestC]) bestC = c;

            uint64_t key = (uint64_t(pts[i].nodeIdx) << 32)
                         | uint64_t(pts[i].localIdx);
            pred[key] = static_cast<int8_t>(bestC);
        }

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
//        (queryRadius + R_TILE).  This set is shared across all tile calls.
//     2. Build a regular 3-D grid of tile centres covering the query sphere.
//        With TILE_STRIDE = 4 m and R_TILE = 6 m every point in the sphere is
//        guaranteed to be within R_TILE of at least one tile centre.
//     3. For each tile: collect ≤ N0_COLLECT_CAP points, run ONNX inference,
//        store per-point predictions (last-writer wins for overlapping tiles).
//     4. Accumulate predictions into per-class SelectionResult and emit
//        classificationComplete().

void KPConvClassifier::startClassification(float cx, float cy, float cz,
                                            float radius)
{
    if (running_) return;

    QString initErr;
    if (!initOrt(&initErr)) {
        emit classificationFailed(initErr);
        return;
    }

    running_ = true;

    QtConcurrent::run([this, cx, cy, cz, radius] {

        // 1. Pre-filter candidate nodes (AABB vs extended sphere)
        const float searchR  = radius + R_TILE;
        const float searchR2 = searchR * searchR;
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

        // 2. Build tile centres (regular grid, keep only those inside the query sphere)
        std::vector<std::array<float,3>> tileCenters;
        const float r2   = radius * radius;
        const float half = TILE_STRIDE * 0.5f;
        for (float tx = cx - radius; tx <= cx + radius + half; tx += TILE_STRIDE)
        for (float ty = cy - radius; ty <= cy + radius + half; ty += TILE_STRIDE)
        for (float tz = cz - radius; tz <= cz + radius + half; tz += TILE_STRIDE) {
            float dx = tx-cx, dy = ty-cy, dz = tz-cz;
            if (dx*dx + dy*dy + dz*dz <= r2)
                tileCenters.push_back({ tx, ty, tz });
        }

        if (tileCenters.empty()) {
            running_ = false;
            emit classificationFailed("Nessun tile generato — raggio troppo piccolo.");
            return;
        }

        // 3. Per-tile inference
        PredMap predictions;
        const int total = static_cast<int>(tileCenters.size());
        int    done        = 0;
        double avgTileTime = 0.0;

        for (auto& tc : tileCenters) {
            auto t0 = std::chrono::steady_clock::now();

            std::vector<CollectedPt> pts;
            pts.reserve(std::min(N0_COLLECT_CAP, 65536));
            collectSphere(tc[0], tc[1], tc[2], R_TILE, candidateNodes, pts);

            // Voxel-downsample to ~training input density (8192 pts / 6m sphere ≈ 0.10 m spacing).
            // Without this step the KPConv radius search finds K=16 neighbours clustered
            // within <0.05 m of each query point, zeroing the spatial kernel correlations.
            if (static_cast<int>(pts.size()) > 512) {
                std::vector<Xyz> xyz_tmp;
                xyz_tmp.reserve(pts.size());
                for (auto& p : pts) xyz_tmp.push_back({ p.x, p.y, p.z });
                // maxOut large: keep all unique voxels (no artificial truncation).
                // The resulting N0 is typically 5 k–20 k for outdoor scans, well within
                // the ONNX model's dynamic N0 capability.
                auto kept = voxelDownsample(xyz_tmp, VS_INPUT, static_cast<int>(pts.size()));
                std::vector<CollectedPt> sampled;
                sampled.reserve(kept.size());
                for (int ki : kept) sampled.push_back(pts[ki]);
                pts = std::move(sampled);
            }

            if (static_cast<int>(pts.size()) >= 16) {
                QString tileErr;
                if (!runOneTile(pts, predictions, &tileErr)) {
                    // Fatal ORT error — abort the whole classification
                    running_ = false;
                    emit classificationFailed(tileErr);
                    return;
                }
            }

            ++done;
            double elapsed = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - t0).count();
            // Rolling average tile time
            avgTileTime += (elapsed - avgTileTime) / done;
            double eta = avgTileTime * (total - done);

            emit classificationProgress(done, total, eta);
        }

        // 4. Build per-class SelectionResult from prediction map
        std::vector<SelectionResult> perClass(NUM_CLASSES);
        for (auto& [key, cls] : predictions) {
            int      nodeIdx  = static_cast<int>(key >> 32);
            uint32_t localIdx = static_cast<uint32_t>(key & 0xFFFFFFFFu);
            auto& sr = perClass[static_cast<int>(cls)];
            sr.byNode[nodeIdx].push_back(localIdx);
            ++sr.totalSelected;
        }

        running_ = false;
        emit classificationComplete(std::move(perClass));
    });
}
