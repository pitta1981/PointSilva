#include "NoiseFilter.h"
#include "ParallelFor.h"
#include <QThreadPool>
#include <QtConcurrent/QtConcurrent>
#include <QFutureWatcher>
#include <cmath>
#include <algorithm>
#include <numeric>
#include <functional>

NoiseFilter::NoiseFilter(ICloudSource* cloud, QObject* parent)
    : QObject(parent), cloud_(cloud) {}

// ── startDetection ────────────────────────────────────────────────────────────

void NoiseFilter::startDetection(float densitySigma, float blobRatioMin)
{
    if (running_) return;
    running_ = true;

    ICloudSource*          cloud = cloud_;
    QPointer<NoiseFilter> self(this);

    using Result = SelectionResult;
    auto* watcher = new QFutureWatcher<Result>(this);

    connect(watcher, &QFutureWatcher<Result>::finished, this,
            [this, self, watcher]() {
                if (self) {
                    running_ = false;
                    emit detectionComplete(watcher->future().takeResult());
                }
                watcher->deleteLater();
            });

    watcher->setFuture(QtConcurrent::run(
    [cloud, densitySigma, blobRatioMin]() -> Result
    {
        const int N = cloud->nodeCount();

        // ── Pass 1: density per LEAF node (metadata only) ─────────────────────
        std::vector<float> density(static_cast<size_t>(N), 0.f);
        double sum  = 0.0, sum2 = 0.0;
        int    nLeaf = 0;

        for (int i = 0; i < N; ++i) {
            const NodeDesc& nd = cloud->node(i);
            if (nd.childMask != 0) continue;   // skip internal nodes

            float vol = nodeVolume(nd.bmin, nd.bmax);
            float d   = (vol > 1e-12f)
                        ? static_cast<float>(nd.pointCount) / vol : 0.f;
            density[static_cast<size_t>(i)] = d;
            sum  += d;
            sum2 += double(d) * d;
            ++nLeaf;
        }

        // Density threshold: anything below mean − k·std is "sparse noise".
        float sparseThr = 0.f;
        if (nLeaf > 1 && densitySigma > 0.f) {
            double mean = sum / nLeaf;
            double var  = sum2 / nLeaf - mean * mean;
            double sig  = (var > 0.0) ? std::sqrt(var) : 0.0;
            sparseThr   = static_cast<float>(mean - densitySigma * sig);
        }

        // ── Pass 2: every leaf decided independently, in parallel ─────────────
        // A leaf's verdict depends on nothing but its own points (and the
        // threshold from pass 1), so the leaves are analysed concurrently, each
        // writing its own slot; the result is assembled afterwards.
        std::vector<int> leaves;
        leaves.reserve(static_cast<size_t>(nLeaf));
        for (int i = 0; i < N; ++i)
            if (cloud->node(i).childMask == 0) leaves.push_back(i);

        // 0 = keep, 1 = flag every point of the leaf.
        std::vector<uint8_t> flagged(leaves.size(), 0);

        // Read-ahead (see ICloudSource::prefetchNode): this pass reads every
        // dense leaf of the cloud, and a reader blocked on a page fault keeps
        // one request in flight; each worker therefore also asks for a leaf a
        // few dozen places ahead of the one it is about to analyse.
        static constexpr int kReadAhead = 64;
        const int nLeaves = static_cast<int>(leaves.size());
        auto prefetch = [&](int k) {
            if (k >= nLeaves) return;
            const int idx = leaves[static_cast<size_t>(k)];
            if (cloud->node(idx).pointCount >= 10
                && density[static_cast<size_t>(idx)] >= sparseThr)
                cloud->prefetchNode(idx);
        };
        for (int k = 0; k < std::min(kReadAhead, nLeaves); ++k) prefetch(k);

        parallelFor(QThreadPool::globalInstance(), nLeaves,
                    [&](int k) {
            prefetch(k + kReadAhead);
            const int nodeIdx = leaves[static_cast<size_t>(k)];
            const NodeDesc& nd = cloud->node(nodeIdx);
            if (nd.pointCount == 0) return;

            // Pass 1 result: sparse leaf → flag all points without loading data.
            if (density[static_cast<size_t>(nodeIdx)] < sparseThr) {
                flagged[static_cast<size_t>(k)] = 1;
                return;
            }

            // Skip trivially small nodes (pass 1 didn't flag them, but
            // PCA on < 10 points is meaningless).
            if (nd.pointCount < 10) return;

            // Read the points in place when the file is mapped; copy otherwise.
            std::vector<Point3f> buf;
            const Point3f* pts = cloud->nodeDataView(nodeIdx);
            uint32_t count = nd.pointCount;
            if (!pts) {
                if (!cloud->loadNodeData(nodeIdx, buf) || buf.empty()) return;
                pts   = buf.data();
                count = static_cast<uint32_t>(buf.size());
            }

            float eval[3], centroid[3];
            if (!pca3(pts, count, eval, centroid))
                return;

            // Eigenvalue ratio: 0 → perfectly planar/linear, 1 → spherical blob.
            const float ratio = (eval[2] > 1e-9f) ? eval[0] / eval[2] : 0.f;
            if (ratio < blobRatioMin) return;   // coherent surface → keep

            flagged[static_cast<size_t>(k)] = 1;   // blob node: flag all points
        });

        Result result;
        for (size_t k = 0; k < leaves.size(); ++k) {
            if (!flagged[k]) continue;
            const int nodeIdx = leaves[k];
            std::vector<uint32_t> all(cloud->node(nodeIdx).pointCount);
            std::iota(all.begin(), all.end(), 0u);
            result.totalSelected  += all.size();
            result.byNode[nodeIdx] = std::move(all);
        }
        return result;
    }));
}

// ── geometry helpers ──────────────────────────────────────────────────────────

float NoiseFilter::nodeVolume(const float* bmin, const float* bmax)
{
    return (bmax[0] - bmin[0]) * (bmax[1] - bmin[1]) * (bmax[2] - bmin[2]);
}

// ── jacobi3 ───────────────────────────────────────────────────────────────────
//   Classic Jacobi diagonalisation for a 3×3 symmetric matrix.
//   On exit: A is diagonal (eigenvalues), evec columns are eigenvectors.
//   Eigenvalues are sorted ascending before return.

void NoiseFilter::jacobi3(float A[3][3], float eval[3], float evec[3][3])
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

        float theta = 0.5f * (A[q][q] - A[p][p]) / A[p][q];
        float t = (theta >= 0.f)
                ? 1.f / (theta + std::sqrt(1.f + theta * theta))
                : 1.f / (theta - std::sqrt(1.f + theta * theta));
        float c = 1.f / std::sqrt(1.f + t * t);
        float s = t * c;

        float App = A[p][p], Aqq = A[q][q], Apq = A[p][q];
        A[p][p] = c*c*App - 2.f*c*s*Apq + s*s*Aqq;
        A[q][q] = s*s*App + 2.f*c*s*Apq + c*c*Aqq;
        A[p][q] = A[q][p] = 0.f;

        int r = 3 - p - q;
        float Apr = A[p][r], Aqr = A[q][r];
        A[p][r] = A[r][p] =  c * Apr - s * Aqr;
        A[q][r] = A[r][q] =  s * Apr + c * Aqr;

        for (int i = 0; i < 3; ++i) {
            float vp = evec[i][p], vq = evec[i][q];
            evec[i][p] =  c * vp - s * vq;
            evec[i][q] =  s * vp + c * vq;
        }
    }

    for (int i = 0; i < 3; ++i) eval[i] = A[i][i];

    // Sort ascending by eigenvalue (3-element bubble sort).
    for (int i = 0; i < 2; ++i)
        for (int j = i + 1; j < 3; ++j)
            if (eval[j] < eval[i]) {
                std::swap(eval[i], eval[j]);
                for (int k = 0; k < 3; ++k) std::swap(evec[k][i], evec[k][j]);
            }
}

// ── pca3 ──────────────────────────────────────────────────────────────────────

bool NoiseFilter::pca3(const Point3f* pts, uint32_t count,
                        float eval[3], float centroid[3])
{
    if (count < 4) return false;

    // Centroid in double precision to avoid cancellation.
    double cx = 0, cy = 0, cz = 0;
    for (uint32_t i = 0; i < count; ++i) {
        cx += pts[i].x; cy += pts[i].y; cz += pts[i].z;
    }
    cx /= count; cy /= count; cz /= count;
    centroid[0] = static_cast<float>(cx);
    centroid[1] = static_cast<float>(cy);
    centroid[2] = static_cast<float>(cz);

    double c00=0, c01=0, c02=0, c11=0, c12=0, c22=0;
    for (uint32_t i = 0; i < count; ++i) {
        double dx = pts[i].x - cx, dy = pts[i].y - cy, dz = pts[i].z - cz;
        c00 += dx*dx; c01 += dx*dy; c02 += dx*dz;
        c11 += dy*dy; c12 += dy*dz;
        c22 += dz*dz;
    }

    float A[3][3] = {
        { float(c00), float(c01), float(c02) },
        { float(c01), float(c11), float(c12) },
        { float(c02), float(c12), float(c22) }
    };

    float evec[3][3];
    jacobi3(A, eval, evec);
    return eval[2] > 1e-9f;
}
