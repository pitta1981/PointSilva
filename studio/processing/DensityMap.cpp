#include "DensityMap.h"
#include <QFile>
#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

// ── Phase 1: per-node density from metadata ───────────────────────────────────

void DensityMap::compute(const ICloudSource& cloud)
{
    const int N = cloud.nodeCount();

    // subtreePts[i] = node i's own points + all descendants' points.
    // Aggregated bottom-up by LEVEL (deepest first), which is valid whatever
    // order the backend numbered its nodes in. Iterating indices in reverse
    // would only be correct if every parent had a lower index than its
    // children — true of the in-memory OOC1 builder, but not something the
    // other backends (or a future builder) promise.
    std::vector<uint64_t> sub(static_cast<size_t>(N));
    int maxLevel = 0;
    for (int i = 0; i < N; ++i) {
        sub[static_cast<size_t>(i)] = cloud.node(i).pointCount;
        maxLevel = std::max(maxLevel, cloud.node(i).level);
    }
    {
        // Counting sort of the node indices by level.
        std::vector<int> start(static_cast<size_t>(maxLevel) + 2, 0);
        for (int i = 0; i < N; ++i) {
            const int lv = std::clamp(cloud.node(i).level, 0, maxLevel);
            ++start[static_cast<size_t>(lv) + 1];
        }
        for (size_t l = 1; l < start.size(); ++l) start[l] += start[l - 1];
        std::vector<int> order(static_cast<size_t>(N));
        std::vector<int> cursor(start.begin(), start.end() - 1);
        for (int i = 0; i < N; ++i) {
            const int lv = std::clamp(cloud.node(i).level, 0, maxLevel);
            order[static_cast<size_t>(cursor[static_cast<size_t>(lv)]++)] = i;
        }
        for (int k = N - 1; k >= 0; --k) {
            const int i = order[static_cast<size_t>(k)];
            const int p = cloud.parentOf(i);
            if (p >= 0)
                sub[static_cast<size_t>(p)] += sub[static_cast<size_t>(i)];
        }
    }

    nodeDensity_.resize(static_cast<size_t>(N));
    float mn = std::numeric_limits<float>::max(), mx = 0.f;

    for (int i = 0; i < N; ++i) {
        const NodeDesc& nd = cloud.node(i);
        float vol = (nd.bmax[0] - nd.bmin[0])
                  * (nd.bmax[1] - nd.bmin[1])
                  * (nd.bmax[2] - nd.bmin[2]);
        float d = (vol > 0.f && sub[static_cast<size_t>(i)] > 0)
                  ? static_cast<float>(sub[static_cast<size_t>(i)]) / vol
                  : 0.f;
        nodeDensity_[static_cast<size_t>(i)] = d;
        if (d > 0.f) {
            if (d < mn) mn = d;
            if (d > mx) mx = d;
        }
    }

    minVal_ = (mn == std::numeric_limits<float>::max()) ? 0.f : mn;
    maxVal_ = mx;
    updateLogRange();
}

// The colormap is logarithmic; its two end points depend only on the range, so
// they are taken once here rather than on every colorize() call (which runs
// once per drawn point in density mode).
void DensityMap::updateLogRange()
{
    logValid_ = (maxVal_ > minVal_ && minVal_ > 0.f);
    logMin_   = logValid_ ? std::log(minVal_) : 0.f;
    logMax_   = logValid_ ? std::log(maxVal_) : 0.f;
}

// ── Phase 2: per-point density via voxel hash-grid ───────────────────────────
//
//   R = 2 × average point spacing within the node.
//   For each point: count all neighbours within radius R (sphere), using a
//   3×3×3 neighbourhood probe in a voxel grid where cell_size = R.
//   density(p) = count / (4/3 π R³)
//
//   O(n) amortised — the grid has at most n filled cells, each probe visits
//   at most 27 cells, and total neighbour comparisons ≈ n × k where k is the
//   average point count per sphere (~30 for R = 2×spacing).

void DensityMap::computeLeafPoints(int nodeIdx,
                                    const Point3f* pts, uint32_t n,
                                    const float bmin[3], const float bmax[3])
{
    if (n == 0) return;

    const float vol = (bmax[0]-bmin[0]) * (bmax[1]-bmin[1]) * (bmax[2]-bmin[2]);
    const float avgSpacing = (vol > 0.f) ? std::cbrt(vol / float(n)) : 1.f;
    const float R  = std::max(avgSpacing * 2.0f, 1e-9f);
    const float R2 = R * R;
    const float sphereVol = (4.f / 3.f) * std::numbers::pi_v<float> * R * R * R;
    const float invR = 1.f / R;

    // Spatial hash: cell (gx,gy,gz) → list of point indices.
    struct CellKey { int32_t x, y, z; };
    struct CellHash {
        size_t operator()(CellKey k) const noexcept {
            size_t h = size_t(uint32_t(k.x)) * 73856093ULL;
            h ^= size_t(uint32_t(k.y)) * 19349663ULL;
            h ^= size_t(uint32_t(k.z)) * 83492791ULL;
            return h;
        }
    };
    struct CellEq {
        bool operator()(CellKey a, CellKey b) const noexcept {
            return a.x == b.x && a.y == b.y && a.z == b.z;
        }
    };

    std::unordered_map<CellKey, std::vector<uint32_t>, CellHash, CellEq> grid;
    grid.reserve(n);

    auto cellOf = [&](const Point3f& p) -> CellKey {
        return {
            static_cast<int32_t>(std::floor((p.x - bmin[0]) * invR)),
            static_cast<int32_t>(std::floor((p.y - bmin[1]) * invR)),
            static_cast<int32_t>(std::floor((p.z - bmin[2]) * invR))
        };
    };

    for (uint32_t i = 0; i < n; ++i)
        grid[cellOf(pts[i])].push_back(i);

    std::vector<float> result(n);
    for (uint32_t i = 0; i < n; ++i) {
        const CellKey ci = cellOf(pts[i]);
        int count = 0;
        for (int ddx = -1; ddx <= 1; ++ddx)
        for (int ddy = -1; ddy <= 1; ++ddy)
        for (int ddz = -1; ddz <= 1; ++ddz) {
            auto it = grid.find({ci.x+ddx, ci.y+ddy, ci.z+ddz});
            if (it == grid.end()) continue;
            for (uint32_t j : it->second) {
                const float ex = pts[j].x - pts[i].x;
                const float ey = pts[j].y - pts[i].y;
                const float ez = pts[j].z - pts[i].z;
                if (ex*ex + ey*ey + ez*ez <= R2) ++count;
            }
        }
        result[i] = static_cast<float>(count) / sphereVol;
    }

    std::lock_guard<std::mutex> lk(pointDensMutex_);
    pointDens_.emplace(nodeIdx, std::move(result));
}

// ── Accessors ─────────────────────────────────────────────────────────────────

const std::vector<float>* DensityMap::pointDensities(int nodeIdx) const
{
    std::lock_guard<std::mutex> lk(pointDensMutex_);
    auto it = pointDens_.find(nodeIdx);
    return (it != pointDens_.end()) ? &it->second : nullptr;
}

// ── Persistence ───────────────────────────────────────────────────────────────

bool DensityMap::save(const QString& path) const
{
    QFile f(path);
    if (!f.open(QIODevice::WriteOnly)) return false;
    const uint32_t N = static_cast<uint32_t>(nodeDensity_.size());
    f.write(reinterpret_cast<const char*>(&N),       sizeof(N));
    f.write(reinterpret_cast<const char*>(&minVal_), sizeof(minVal_));
    f.write(reinterpret_cast<const char*>(&maxVal_), sizeof(maxVal_));
    f.write(reinterpret_cast<const char*>(nodeDensity_.data()),
            static_cast<qint64>(N) * sizeof(float));
    return f.error() == QFile::NoError;
}

bool DensityMap::load(const QString& path)
{
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) return false;
    uint32_t N; float mn, mx;
    if (f.read(reinterpret_cast<char*>(&N),  sizeof(N))  != sizeof(N))  return false;
    if (f.read(reinterpret_cast<char*>(&mn), sizeof(mn)) != sizeof(mn)) return false;
    if (f.read(reinterpret_cast<char*>(&mx), sizeof(mx)) != sizeof(mx)) return false;
    // The count comes from the file: check it against the file's own size
    // before allocating on its word.
    if (static_cast<qint64>(N) * static_cast<qint64>(sizeof(float))
            != f.size() - f.pos())
        return false;
    nodeDensity_.resize(N);
    const qint64 expected = static_cast<qint64>(N) * sizeof(float);
    if (f.read(reinterpret_cast<char*>(nodeDensity_.data()), expected) != expected) {
        nodeDensity_.clear(); return false;
    }
    minVal_ = mn; maxVal_ = mx;
    updateLogRange();
    return true;
}

// ── Colormap ──────────────────────────────────────────────────────────────────

std::array<uint8_t, 3> DensityMap::colorize(float density) const
{
    float t = 0.f;
    if (logValid_ && density > 0.f) {
        const float lval = std::log(std::max(density, minVal_));
        const float lmin = logMin_;
        const float lmax = logMax_;
        if (lmax > lmin)
            t = (lval - lmin) / (lmax - lmin);
        if (t < 0.f) t = 0.f;
        if (t > 1.f) t = 1.f;
    }

    struct Stop { float t; int r, g, b; };
    static constexpr Stop stops[5] = {
        {0.00f,   0,   0, 220},
        {0.25f,   0, 210, 210},
        {0.50f,   0, 200,   0},
        {0.75f, 210, 210,   0},
        {1.00f, 220,   0,   0},
    };

    int s = 0;
    while (s < 3 && t > stops[s + 1].t) ++s;

    const float span = stops[s + 1].t - stops[s].t;
    const float f    = (span > 0.f) ? (t - stops[s].t) / span : 0.f;

    return {
        static_cast<uint8_t>(stops[s].r + static_cast<int>(f * float(stops[s+1].r - stops[s].r) + 0.5f)),
        static_cast<uint8_t>(stops[s].g + static_cast<int>(f * float(stops[s+1].g - stops[s].g) + 0.5f)),
        static_cast<uint8_t>(stops[s].b + static_cast<int>(f * float(stops[s+1].b - stops[s].b) + 0.5f)),
    };
}
