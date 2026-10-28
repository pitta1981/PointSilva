#include "TressDetector.h"
#include <QtConcurrent/QtConcurrent>
#include <QFutureWatcher>
#include <cmath>
#include <algorithm>
#include <numeric>
#include <vector>
#include <array>
#include <unordered_map>
#include <cstdint>

#if defined(_OPENMP)
#include <omp.h>
#endif

TressDetector::TressDetector(ICloudSource* cloud, QObject* parent)
    : QObject(parent), cloud_(cloud) {}

// ── TressStats::summary ───────────────────────────────────────────────────────

QString TressStats::summary() const
{
    QString s = QStringLiteral("%1 pts → %2 after ground → %3 clusters, %4 braids")
                    .arg(gathered).arg(afterGround).arg(clusters).arg(accepted);

    // List the criteria that actually rejected something, biggest first: that
    // is the knob worth turning when braids are being missed.
    std::vector<std::pair<int, const char*>> rej = {
        { rejTooSmall,    "too small"  }, { rejTooBig,      "too big"     },
        { rejHeight,      "height"     }, { rejAspect,      "aspect"      },
        { rejLinearity,   "linearity"  }, { rejVerticality, "verticality" },
        { rejTube,        "thickness"  }, { rejDegenerate,  "degenerate"  },
    };
    std::sort(rej.begin(), rej.end(),
              [](const auto& a, const auto& b) { return a.first > b.first; });

    QStringList parts;
    for (const auto& [n, name] : rej)
        if (n > 0) parts << QStringLiteral("%1 %2").arg(n).arg(QLatin1String(name));
    if (!parts.isEmpty())
        s += QStringLiteral("  |  rejected: ") + parts.join(QStringLiteral(", "));
    return s;
}

namespace {

// A point kept by the gather pass, tagged with its origin so the confirmed
// clusters can be turned back into a SelectionResult at the end.
struct GatheredPt {
    float    x, y, z;
    int32_t  nodeIdx;
    uint32_t localIdx;
};

// Why a cluster was not accepted. Also drives refinement: anything but Accept
// and TooSmall is worth re-clustering at a finer tolerance, since an oversized
// or misshapen cluster may be several braids (or a braid plus a wall) fused
// together, whereas a too-small one only ever gets smaller.
enum class Verdict : uint8_t {
    Accept, TooSmall, TooBig, Height, Aspect, Linearity, Verticality, Tube, Degenerate
};

// ── aabbMinDistSq ─────────────────────────────────────────────────────────────
// Squared distance from (x,y,z) to the nearest point of AABB [bmin,bmax];
// zero when the query point is inside. Same helper as NeighborSearch.

float aabbMinDistSq(const float* bmin, const float* bmax,
                    float x, float y, float z)
{
    const float dx = std::max({bmin[0] - x, 0.f, x - bmax[0]});
    const float dy = std::max({bmin[1] - y, 0.f, y - bmax[1]});
    const float dz = std::max({bmin[2] - z, 0.f, z - bmax[2]});
    return dx*dx + dy*dy + dz*dz;
}

// ── voxel key packing ─────────────────────────────────────────────────────────
// Cell coordinates are taken RELATIVE to the query centre, so their range is
// only ±radius/tol (a few hundred at most, even after refinement) and three of
// them pack into one int64 with room to spare. The bias keeps negatives positive.

constexpr int32_t kKeyBias = 1 << 20;   // ±1M cells per axis

inline int64_t packKey(int32_t ix, int32_t iy, int32_t iz)
{
    return (static_cast<int64_t>(ix + kKeyBias) << 42)
         | (static_cast<int64_t>(iy + kKeyBias) << 21)
         |  static_cast<int64_t>(iz + kKeyBias);
}

// ── jacobi3 ───────────────────────────────────────────────────────────────────
// Classic Jacobi diagonalisation of a 3×3 symmetric matrix. On exit A is
// diagonal, evec columns are the eigenvectors, and both are sorted so that
// eigenvalues ascend (λ0 ≤ λ1 ≤ λ2).

void jacobi3(float A[3][3], float eval[3], float evec[3][3])
{
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            evec[i][j] = (i == j) ? 1.f : 0.f;

    for (int iter = 0; iter < 50; ++iter) {
        int p = 0, q = 1;
        float maxOff = std::abs(A[0][1]);
        if (std::abs(A[0][2]) > maxOff) { p = 0; q = 2; maxOff = std::abs(A[0][2]); }
        if (std::abs(A[1][2]) > maxOff) { p = 1; q = 2; maxOff = std::abs(A[1][2]); }
        if (maxOff < 1e-10f) break;

        const float theta = 0.5f * (A[q][q] - A[p][p]) / A[p][q];
        const float t = (theta >= 0.f)
                      ?  1.f / (theta + std::sqrt(1.f + theta * theta))
                      :  1.f / (theta - std::sqrt(1.f + theta * theta));
        const float c = 1.f / std::sqrt(1.f + t * t);
        const float s = t * c;

        const float App = A[p][p], Aqq = A[q][q], Apq = A[p][q];
        A[p][p] = c*c*App - 2.f*c*s*Apq + s*s*Aqq;
        A[q][q] = s*s*App + 2.f*c*s*Apq + c*c*Aqq;
        A[p][q] = A[q][p] = 0.f;

        const int r = 3 - p - q;
        const float Apr = A[p][r], Aqr = A[q][r];
        A[p][r] = A[r][p] = c * Apr - s * Aqr;
        A[q][r] = A[r][q] = s * Apr + c * Aqr;

        for (int i = 0; i < 3; ++i) {
            const float vp = evec[i][p], vq = evec[i][q];
            evec[i][p] = c * vp - s * vq;
            evec[i][q] = s * vp + c * vq;
        }
    }

    for (int i = 0; i < 3; ++i) eval[i] = A[i][i];

    for (int i = 0; i < 2; ++i)
        for (int j = i + 1; j < 3; ++j)
            if (eval[j] < eval[i]) {
                std::swap(eval[i], eval[j]);
                for (int k = 0; k < 3; ++k) std::swap(evec[k][i], evec[k][j]);
            }
}

// ── pca3 ──────────────────────────────────────────────────────────────────────
// PCA over the subset pts[idx[0..count)]. Fills eval[3] (ascending), evec
// (columns matching eval) and centroid[3]. False if degenerate.

bool pca3(const std::vector<GatheredPt>& pts, const int32_t* idx, int count,
          float eval[3], float evec[3][3], float centroid[3])
{
    if (count < 4) return false;

    // Centroid in double precision to avoid cancellation.
    double cx = 0, cy = 0, cz = 0;
    for (int i = 0; i < count; ++i) {
        const GatheredPt& g = pts[idx[i]];
        cx += g.x; cy += g.y; cz += g.z;
    }
    cx /= count; cy /= count; cz /= count;
    centroid[0] = static_cast<float>(cx);
    centroid[1] = static_cast<float>(cy);
    centroid[2] = static_cast<float>(cz);

    double c00=0, c01=0, c02=0, c11=0, c12=0, c22=0;
    for (int i = 0; i < count; ++i) {
        const GatheredPt& g = pts[idx[i]];
        const double dx = g.x - cx, dy = g.y - cy, dz = g.z - cz;
        c00 += dx*dx; c01 += dx*dy; c02 += dx*dz;
        c11 += dy*dy; c12 += dy*dz;
        c22 += dz*dz;
    }

    float A[3][3] = {
        { float(c00), float(c01), float(c02) },
        { float(c01), float(c11), float(c12) },
        { float(c02), float(c12), float(c22) }
    };

    jacobi3(A, eval, evec);
    return eval[2] > 1e-9f;
}

// ── clusterSubset ─────────────────────────────────────────────────────────────
// Euclidean clustering of pts[subset] via a voxel grid of side `tol`: occupied
// cells are joined into connected components across their 26-neighbourhood.
// Two points in diagonally touching cells are at most tol·√3 apart, so the grid
// is a close (and O(n)) stand-in for a true Euclidean clustering.
// Cell coordinates are taken relative to (ox,oy,oz) to keep the keys small.

void clusterSubset(const std::vector<GatheredPt>& pts,
                   const std::vector<int32_t>& subset,
                   float ox, float oy, float oz, float tol,
                   std::vector<std::vector<int32_t>>& groups)
{
    groups.clear();
    if (subset.empty()) return;

    const float inv = 1.0f / tol;
    auto cellOfPoint = [&](const GatheredPt& g) {
        return std::array<int32_t,3>{
            static_cast<int32_t>(std::floor((g.x - ox) * inv)),
            static_cast<int32_t>(std::floor((g.y - oy) * inv)),
            static_cast<int32_t>(std::floor((g.z - oz) * inv))
        };
    };

    std::unordered_map<int64_t, int32_t> keyToCell;
    keyToCell.reserve(subset.size());
    std::vector<std::array<int32_t,3>> cellCoord;
    std::vector<int32_t> cellOf(subset.size());

    for (size_t i = 0; i < subset.size(); ++i) {
        const auto c = cellOfPoint(pts[subset[i]]);
        const int64_t key = packKey(c[0], c[1], c[2]);
        auto it = keyToCell.find(key);
        if (it == keyToCell.end()) {
            const int32_t id = static_cast<int32_t>(cellCoord.size());
            cellCoord.push_back(c);
            it = keyToCell.emplace(key, id).first;
        }
        cellOf[i] = it->second;
    }

    // Connected components over the occupied cells (iterative flood fill).
    std::vector<int32_t> cellCluster(cellCoord.size(), -1);
    std::vector<int32_t> stack;
    int32_t nClusters = 0;
    for (size_t seed = 0; seed < cellCoord.size(); ++seed) {
        if (cellCluster[seed] != -1) continue;
        cellCluster[seed] = nClusters;
        stack.push_back(static_cast<int32_t>(seed));
        while (!stack.empty()) {
            const int32_t cur = stack.back(); stack.pop_back();
            const auto c = cellCoord[cur];
            for (int dx = -1; dx <= 1; ++dx)
            for (int dy = -1; dy <= 1; ++dy)
            for (int dz = -1; dz <= 1; ++dz) {
                if (dx == 0 && dy == 0 && dz == 0) continue;
                auto it = keyToCell.find(packKey(c[0]+dx, c[1]+dy, c[2]+dz));
                if (it == keyToCell.end()) continue;
                if (cellCluster[it->second] != -1) continue;
                cellCluster[it->second] = nClusters;
                stack.push_back(it->second);
            }
        }
        ++nClusters;
    }

    groups.assign(nClusters, {});
    for (size_t i = 0; i < subset.size(); ++i)
        groups[cellCluster[cellOf[i]]].push_back(subset[i]);
}

// ── classifyCluster ───────────────────────────────────────────────────────────
// Is this cluster a braid? Returns the first criterion it fails, so callers can
// both tally rejections and decide whether refining it is worthwhile.

Verdict classifyCluster(const std::vector<GatheredPt>& pts,
                        const int32_t* idx, int count,
                        const TressDetector::Params& params)
{
    if (count < params.minClusterPts) return Verdict::TooSmall;
    if (count > params.maxClusterPts) return Verdict::TooBig;

    // Cluster bbox — now a TIGHT box around the points, so unlike a node AABB
    // its shape really does describe the object.
    float bmin[3] = { pts[idx[0]].x, pts[idx[0]].y, pts[idx[0]].z };
    float bmax[3] = { bmin[0], bmin[1], bmin[2] };
    for (int i = 1; i < count; ++i) {
        const GatheredPt& g = pts[idx[i]];
        bmin[0] = std::min(bmin[0], g.x); bmax[0] = std::max(bmax[0], g.x);
        bmin[1] = std::min(bmin[1], g.y); bmax[1] = std::max(bmax[1], g.y);
        bmin[2] = std::min(bmin[2], g.z); bmax[2] = std::max(bmax[2], g.z);
    }

    const float height = bmax[2] - bmin[2];   // Z = world up
    if (height < params.minHeight || height > params.maxHeight) return Verdict::Height;

    const float horiz = std::max(bmax[0] - bmin[0], bmax[1] - bmin[1]);
    if (height / std::max(horiz, 1e-6f) < params.minVerticalAspect) return Verdict::Aspect;

    float eval[3], evec[3][3], centroid[3];
    if (!pca3(pts, idx, count, eval, evec, centroid)) return Verdict::Degenerate;

    // Linearity (Weinmann et al.): 0 → planar/blob, 1 → perfect filament.
    if ((eval[2] - eval[1]) / eval[2] < params.linearityMin) return Verdict::Linearity;

    // Principal axis = eigenvector of the largest eigenvalue (column 2).
    const float vx = evec[0][2], vy = evec[1][2], vz = evec[2][2];
    const float vlen = std::sqrt(vx*vx + vy*vy + vz*vz);
    if (vlen < 1e-9f) return Verdict::Degenerate;
    if (std::abs(vz) / vlen < params.verticalityMin) return Verdict::Verticality;

    // RMS perpendicular distance from the fitted 3-D line (tube radius):
    // rejects wide diffuse clusters that pass the tests above.
    const float ux = vx/vlen, uy = vy/vlen, uz = vz/vlen;
    double sumR2 = 0.0;
    for (int i = 0; i < count; ++i) {
        const GatheredPt& g = pts[idx[i]];
        const float dx = g.x - centroid[0];
        const float dy = g.y - centroid[1];
        const float dz = g.z - centroid[2];
        const float t  = dx*ux + dy*uy + dz*uz;
        const float rx = dx - t*ux, ry = dy - t*uy, rz = dz - t*uz;
        sumR2 += double(rx*rx + ry*ry + rz*rz);
    }
    if (std::sqrt(sumR2 / count) > params.maxTubeRadius) return Verdict::Tube;

    return Verdict::Accept;
}

} // namespace

// ── startDetection ────────────────────────────────────────────────────────────

void TressDetector::startDetection(float x, float y, float z, const Params& params)
{
    if (running_ || !cloud_ || cloud_->nodeCount() == 0) return;
    running_ = true;

    ICloudSource* cloud = cloud_;
    QPointer<TressDetector> self(this);

    using Payload = std::pair<SelectionResult, TressStats>;
    auto* watcher = new QFutureWatcher<Payload>(this);
    connect(watcher, &QFutureWatcher<Payload>::finished, this,
            [this, self, watcher]() {
                if (self) {
                    running_ = false;
                    const Payload p = watcher->result();
                    emit detectionComplete(p.first, p.second);
                }
                watcher->deleteLater();
            });

    watcher->setFuture(QtConcurrent::run(
        [cloud, x, y, z, params]() -> Payload
    {
        TressStats stats;
        const float r2 = params.radius * params.radius;

        // ── Pass 1: node prefilter (metadata only, no I/O) ───────────────────
        std::vector<int> candidates;
        for (int ni = 0; ni < cloud->nodeCount(); ++ni) {
            const NodeDesc& nd = cloud->node(ni);
            if (nd.pointCount == 0) continue;
            if (aabbMinDistSq(nd.bmin, nd.bmax, x, y, z) <= r2)
                candidates.push_back(ni);
        }
        if (candidates.empty()) return { {}, stats };

        // ── Pass 2: parallel gather of the points inside the sphere ──────────
        // One chunk per candidate node, each written by exactly one thread, so
        // no synchronisation is needed; the chunks are concatenated afterwards.
        const int nCand = static_cast<int>(candidates.size());
        std::vector<std::vector<GatheredPt>> chunks(nCand);

#if defined(_OPENMP)
#       pragma omp parallel for schedule(dynamic)
#endif
        for (int ci = 0; ci < nCand; ++ci) {
            const int ni = candidates[ci];
            const uint32_t cnt = cloud->nodeDataCount(ni);
            if (cnt == 0) continue;

            std::vector<Point3f> fallback;
            const Point3f* pts = cloud->nodeDataView(ni);   // zero-copy when mmap'd
            if (!pts) {
                if (!cloud->loadNodeData(ni, fallback)) continue;
                pts = fallback.data();
            }

            std::vector<GatheredPt>& out = chunks[ci];
            for (uint32_t pi = 0; pi < cnt; ++pi) {
                const Point3f& p = pts[pi];
                const float dx = p.x - x, dy = p.y - y, dz = p.z - z;
                if (dx*dx + dy*dy + dz*dz > r2) continue;
                out.push_back({ p.x, p.y, p.z, ni, pi });
            }
        }

        std::vector<GatheredPt> pts;
        {
            size_t total = 0;
            for (const auto& c : chunks) total += c.size();
            pts.reserve(total);
            for (auto& c : chunks) {
                pts.insert(pts.end(), c.begin(), c.end());
                c.clear();
                c.shrink_to_fit();
            }
        }
        stats.gathered = static_cast<int>(pts.size());
        if (static_cast<int>(pts.size()) < params.minClusterPts)
            return { {}, stats };

        // ── Pass 3: local ground removal ─────────────────────────────────────
        // A person walking has their feet on the ground, so their points would
        // otherwise connect straight into it and vanish inside one huge cluster.
        // Estimating the ground per column (rather than as one global plane)
        // follows sloped and uneven terrain. Where nothing lies beneath a braid
        // its own lowest point becomes the local "ground" and it simply loses a
        // bottom slice — it still clusters and is still detected.
        if (params.groundClearance > 0.f) {
            const float ginv = 1.0f / params.groundCellSize;
            auto columnKey = [&](const GatheredPt& g) {
                return packKey(static_cast<int32_t>(std::floor((g.x - x) * ginv)),
                               static_cast<int32_t>(std::floor((g.y - y) * ginv)), 0);
            };

            std::unordered_map<int64_t, float> groundZ;
            groundZ.reserve(pts.size() / 8 + 1);
            for (const auto& g : pts) {
                auto it = groundZ.find(columnKey(g));
                if (it == groundZ.end()) groundZ.emplace(columnKey(g), g.z);
                else                     it->second = std::min(it->second, g.z);
            }

            std::vector<GatheredPt> kept;
            kept.reserve(pts.size() / 4 + 1);
            for (const auto& g : pts)
                if (g.z >= groundZ[columnKey(g)] + params.groundClearance)
                    kept.push_back(g);
            pts.swap(kept);
        }
        stats.afterGround = static_cast<int>(pts.size());
        if (static_cast<int>(pts.size()) < params.minClusterPts)
            return { {}, stats };

        // ── Pass 4: cluster → classify → refine ──────────────────────────────
        // Work queue over (subset, tolerance, depth). A cluster rejected for any
        // reason other than being too small may be several braids — or a braid
        // plus a wall — fused into one blob, so it is re-clustered at a finer
        // tolerance and its parts re-tested.
        struct WorkItem { std::vector<int32_t> idx; float tol; int depth; };

        std::vector<int32_t> all(pts.size());
        std::iota(all.begin(), all.end(), 0);

        std::vector<WorkItem> queue;
        queue.push_back({ std::move(all), params.clusterTol, 0 });

        std::vector<std::vector<int32_t>> accepted;

        while (!queue.empty()) {
            const WorkItem work = std::move(queue.back());
            queue.pop_back();

            std::vector<std::vector<int32_t>> groups;
            clusterSubset(pts, work.idx, x, y, z, work.tol, groups);

            // Classification is independent per cluster → parallel; the verdicts
            // are tallied afterwards so the counters stay race-free.
            std::vector<Verdict> verdicts(groups.size(), Verdict::TooSmall);
            const int nGroups = static_cast<int>(groups.size());

#if defined(_OPENMP)
#           pragma omp parallel for schedule(dynamic)
#endif
            for (int g = 0; g < nGroups; ++g)
                verdicts[g] = classifyCluster(pts, groups[g].data(),
                                              static_cast<int>(groups[g].size()),
                                              params);

            for (int g = 0; g < nGroups; ++g) {
                ++stats.clusters;
                const int sz = static_cast<int>(groups[g].size());

                if (verdicts[g] == Verdict::Accept) {
                    ++stats.accepted;
                    accepted.push_back(std::move(groups[g]));
                    continue;
                }

                // A cluster that keeps failing at the finest level is counted
                // once, at the level where refinement gives up on it.
                const bool canRefine =
                    work.depth < params.refineDepth &&
                    verdicts[g] != Verdict::TooSmall &&
                    sz >= params.minClusterPts &&
                    sz <= params.refineMaxPts;

                if (canRefine) {
                    queue.push_back({ std::move(groups[g]),
                                      work.tol * params.refineFactor,
                                      work.depth + 1 });
                    continue;
                }

                switch (verdicts[g]) {
                    case Verdict::TooSmall:    ++stats.rejTooSmall;    break;
                    case Verdict::TooBig:      ++stats.rejTooBig;      break;
                    case Verdict::Height:      ++stats.rejHeight;      break;
                    case Verdict::Aspect:      ++stats.rejAspect;      break;
                    case Verdict::Linearity:   ++stats.rejLinearity;   break;
                    case Verdict::Verticality: ++stats.rejVerticality; break;
                    case Verdict::Tube:        ++stats.rejTube;        break;
                    case Verdict::Degenerate:  ++stats.rejDegenerate;  break;
                    case Verdict::Accept:                              break;
                }
            }
        }

        // ── Rebuild a SelectionResult from the confirmed clusters ────────────
        // Only the braid points are flagged, never a whole node.
        SelectionResult res;
        for (const auto& cluster : accepted)
            for (int32_t i : cluster) {
                const GatheredPt& g = pts[i];
                res.byNode[g.nodeIdx].push_back(g.localIdx);
                ++res.totalSelected;
            }
        return { res, stats };
    }));
}
