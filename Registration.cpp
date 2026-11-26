#include "Registration.h"
#include "ICloudSource.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <thread>

// ── Small dense linear algebra ───────────────────────────────────────────────

namespace {

// Cyclic Jacobi eigen-decomposition of a symmetric N×N matrix: a is
// destroyed, w gets the eigenvalues, the COLUMNS of v the eigenvectors.
template <int N>
void jacobiEigen(double a[N][N], double w[N], double v[N][N])
{
    for (int i = 0; i < N; ++i)
        for (int j = 0; j < N; ++j) v[i][j] = (i == j) ? 1.0 : 0.0;
    for (int sweep = 0; sweep < 60; ++sweep) {
        double off = 0.0;
        for (int p = 0; p < N; ++p)
            for (int q = p + 1; q < N; ++q) off += a[p][q] * a[p][q];
        if (off < 1e-30) break;
        for (int p = 0; p < N; ++p)
            for (int q = p + 1; q < N; ++q) {
                if (std::abs(a[p][q]) < 1e-300) continue;
                const double theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
                const double t = (theta >= 0 ? 1.0 : -1.0) / (std::abs(theta) + std::sqrt(theta * theta + 1.0));
                const double c = 1.0 / std::sqrt(t * t + 1.0), s = t * c;
                for (int k = 0; k < N; ++k) {
                    const double akp = a[k][p], akq = a[k][q];
                    a[k][p] = c * akp - s * akq;
                    a[k][q] = s * akp + c * akq;
                }
                for (int k = 0; k < N; ++k) {
                    const double apk = a[p][k], aqk = a[q][k];
                    a[p][k] = c * apk - s * aqk;
                    a[q][k] = s * apk + c * aqk;
                }
                for (int k = 0; k < N; ++k) {
                    const double vkp = v[k][p], vkq = v[k][q];
                    v[k][p] = c * vkp - s * vkq;
                    v[k][q] = s * vkp + c * vkq;
                }
            }
    }
    for (int i = 0; i < N; ++i) w[i] = a[i][i];
}

// Rotation matrix of a unit quaternion (w, x, y, z).
void quatToR(const double q[4], double R[3][3])
{
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    R[0][0] = 1 - 2 * (y * y + z * z); R[0][1] = 2 * (x * y - w * z);     R[0][2] = 2 * (x * z + w * y);
    R[1][0] = 2 * (x * y + w * z);     R[1][1] = 1 - 2 * (x * x + z * z); R[1][2] = 2 * (y * z - w * x);
    R[2][0] = 2 * (x * z - w * y);     R[2][1] = 2 * (y * z + w * x);     R[2][2] = 1 - 2 * (x * x + y * y);
}

// Rodrigues: rotation by the axis-angle vector w.
void rodrigues(const double w[3], double R[3][3])
{
    const double th = std::sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
    if (th < 1e-12) {
        // First order, still orthonormal enough at this size.
        R[0][0] = 1;     R[0][1] = -w[2]; R[0][2] = w[1];
        R[1][0] = w[2];  R[1][1] = 1;     R[1][2] = -w[0];
        R[2][0] = -w[1]; R[2][1] = w[0];  R[2][2] = 1;
        return;
    }
    const double k[3] = { w[0] / th, w[1] / th, w[2] / th };
    const double c = std::cos(th), s = std::sin(th), C = 1 - c;
    R[0][0] = c + k[0] * k[0] * C;        R[0][1] = k[0] * k[1] * C - k[2] * s; R[0][2] = k[0] * k[2] * C + k[1] * s;
    R[1][0] = k[1] * k[0] * C + k[2] * s; R[1][1] = c + k[1] * k[1] * C;        R[1][2] = k[1] * k[2] * C - k[0] * s;
    R[2][0] = k[2] * k[0] * C - k[1] * s; R[2][1] = k[2] * k[1] * C + k[0] * s; R[2][2] = c + k[2] * k[2] * C;
}

// Re-orthonormalises a rotation that accumulated rounding (via its quaternion).
void orthonormalise(double R[3][3])
{
    double K[4][4] = {
        { R[0][0] + R[1][1] + R[2][2], R[2][1] - R[1][2], R[0][2] - R[2][0], R[1][0] - R[0][1] },
        { R[2][1] - R[1][2], R[0][0] - R[1][1] - R[2][2], R[0][1] + R[1][0], R[0][2] + R[2][0] },
        { R[0][2] - R[2][0], R[0][1] + R[1][0], R[1][1] - R[0][0] - R[2][2], R[1][2] + R[2][1] },
        { R[1][0] - R[0][1], R[0][2] + R[2][0], R[1][2] + R[2][1], R[2][2] - R[0][0] - R[1][1] },
    };
    double w[4], v[4][4];
    jacobiEigen<4>(K, w, v);
    const int best = int(std::max_element(w, w + 4) - w);
    const double q[4] = { v[0][best], v[1][best], v[2][best], v[3][best] };
    quatToR(q, R);
}

// Solves the 6×6 symmetric positive (semi)definite system H x = b by
// Cholesky, with H damped slightly so a degenerate direction (a scene of a
// single plane slides freely along it) stays put instead of blowing up.
bool solve6(const double Hin[6][6], const double b[6], double x[6])
{
    double H[6][6];
    double tr = 0.0;
    for (int i = 0; i < 6; ++i) tr += Hin[i][i];
    const double lambda = std::max(1e-12, 1e-6 * tr / 6.0);
    for (int i = 0; i < 6; ++i)
        for (int j = 0; j < 6; ++j) H[i][j] = Hin[i][j] + (i == j ? lambda : 0.0);
    double L[6][6] = {};
    for (int i = 0; i < 6; ++i)
        for (int j = 0; j <= i; ++j) {
            double s = H[i][j];
            for (int k = 0; k < j; ++k) s -= L[i][k] * L[j][k];
            if (i == j) {
                if (s <= 0.0) return false;
                L[i][i] = std::sqrt(s);
            } else {
                L[i][j] = s / L[j][j];
            }
        }
    double y[6];
    for (int i = 0; i < 6; ++i) {
        double s = b[i];
        for (int k = 0; k < i; ++k) s -= L[i][k] * y[k];
        y[i] = s / L[i][i];
    }
    for (int i = 5; i >= 0; --i) {
        double s = y[i];
        for (int k = i + 1; k < 6; ++k) s -= L[k][i] * x[k];
        x[i] = s / L[i][i];
    }
    return true;
}

// Runs fn(begin, end, worker) over [0, n) on all cores, in chunks handed out
// from one counter. Returns the number of workers used (fn's `worker` < it).
template <class Fn>
int parallelChunks(size_t n, Fn&& fn)
{
    const unsigned hw = std::max(1u, std::thread::hardware_concurrency());
    const int workers = int(std::max<size_t>(1, std::min<size_t>(hw, n / 2048 + 1)));
    constexpr size_t kChunk = 2048;
    std::atomic<size_t> next{0};
    auto work = [&](int wid) {
        for (size_t b; (b = next.fetch_add(kChunk)) < n; ) fn(b, std::min(n, b + kChunk), wid);
    };
    std::vector<std::thread> th;
    for (int w = 1; w < workers; ++w) th.emplace_back(work, w);
    work(0);
    for (auto& t : th) t.join();
    return workers;
}

inline double coord(const Vec3d& p, int a) { return a == 0 ? p.x : (a == 1 ? p.y : p.z); }

} // namespace

// ── Rigid3d ──────────────────────────────────────────────────────────────────

Vec3d Rigid3d::apply(const Vec3d& p) const
{
    return { R[0][0] * p.x + R[0][1] * p.y + R[0][2] * p.z + t[0],
             R[1][0] * p.x + R[1][1] * p.y + R[1][2] * p.z + t[1],
             R[2][0] * p.x + R[2][1] * p.y + R[2][2] * p.z + t[2] };
}

Rigid3d Rigid3d::inverse() const
{
    Rigid3d o;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) o.R[i][j] = R[j][i];
    for (int i = 0; i < 3; ++i)
        o.t[i] = -(o.R[i][0] * t[0] + o.R[i][1] * t[1] + o.R[i][2] * t[2]);
    return o;
}

Rigid3d Rigid3d::operator*(const Rigid3d& o) const
{
    Rigid3d r;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            r.R[i][j] = R[i][0] * o.R[0][j] + R[i][1] * o.R[1][j] + R[i][2] * o.R[2][j];
    const Vec3d tt = apply({ o.t[0], o.t[1], o.t[2] });
    r.t[0] = tt.x; r.t[1] = tt.y; r.t[2] = tt.z;
    return r;
}

Rigid3d Rigid3d::translation(double x, double y, double z)
{
    Rigid3d r;
    r.t[0] = x; r.t[1] = y; r.t[2] = z;
    return r;
}

std::array<double, 16> Rigid3d::toMatrix() const
{
    return { R[0][0], R[0][1], R[0][2], t[0],
             R[1][0], R[1][1], R[1][2], t[1],
             R[2][0], R[2][1], R[2][2], t[2],
             0, 0, 0, 1 };
}

bool Rigid3d::fromMatrix(const double m[16], Rigid3d& out)
{
    for (int i = 0; i < 16; ++i)
        if (!std::isfinite(m[i])) return false;
    if (std::abs(m[12]) > 1e-9 || std::abs(m[13]) > 1e-9 || std::abs(m[14]) > 1e-9 || std::abs(m[15] - 1) > 1e-9)
        return false;
    Rigid3d r;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) r.R[i][j] = m[4 * i + j];
        r.t[i] = m[4 * i + 3];
    }
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
            const double d = r.R[i][0] * r.R[j][0] + r.R[i][1] * r.R[j][1] + r.R[i][2] * r.R[j][2];
            if (std::abs(d - (i == j ? 1.0 : 0.0)) > 1e-6) return false;
        }
    const double det = r.R[0][0] * (r.R[1][1] * r.R[2][2] - r.R[1][2] * r.R[2][1])
                     - r.R[0][1] * (r.R[1][0] * r.R[2][2] - r.R[1][2] * r.R[2][0])
                     + r.R[0][2] * (r.R[1][0] * r.R[2][1] - r.R[1][1] * r.R[2][0]);
    if (det < 0) return false;
    out = r;
    return true;
}

double Rigid3d::angleDeg() const
{
    const double c = std::clamp((R[0][0] + R[1][1] + R[2][2] - 1.0) * 0.5, -1.0, 1.0);
    return std::acos(c) * 180.0 / M_PI;
}

double Rigid3d::translationNorm() const
{
    return std::sqrt(t[0] * t[0] + t[1] * t[1] + t[2] * t[2]);
}

std::string rigidToText(const Rigid3d& T)
{
    const auto m = T.toMatrix();
    std::ostringstream o;
    o << std::setprecision(17);
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) o << m[4 * i + j] << (j < 3 ? ' ' : '\n');
    return o.str();
}

bool rigidFromText(const std::string& text, Rigid3d& out)
{
    std::string t = text;
    std::replace_if(t.begin(), t.end(), [](char c) { return c == ',' || c == ';'; }, ' ');
    std::istringstream in(t);
    double m[16];
    for (double& v : m)
        if (!(in >> v)) return false;
    std::string extra;
    if (in >> extra) return false;
    return Rigid3d::fromMatrix(m, out);
}

// ── Coarse alignment from pairs (Horn's quaternion method) ───────────────────

bool fitRigid(const std::vector<Vec3d>& src, const std::vector<Vec3d>& dst,
              Rigid3d& out, std::vector<double>* residuals, double* rms,
              const std::vector<double>* weights)
{
    const size_t n = src.size();
    if (n < 3 || dst.size() != n) return false;
    double W = 0, cs[3] = {}, cd[3] = {};
    for (size_t i = 0; i < n; ++i) {
        const double w = weights ? (*weights)[i] : 1.0;
        W += w;
        cs[0] += w * src[i].x; cs[1] += w * src[i].y; cs[2] += w * src[i].z;
        cd[0] += w * dst[i].x; cd[1] += w * dst[i].y; cd[2] += w * dst[i].z;
    }
    if (W <= 0) return false;
    for (int k = 0; k < 3; ++k) { cs[k] /= W; cd[k] /= W; }

    // Cross-covariance S_ab = Σ w p'_a q'_b, and the spread of the source
    // pairs (to refuse collinear picks).
    double S[3][3] = {}, C[3][3] = {};
    for (size_t i = 0; i < n; ++i) {
        const double w = weights ? (*weights)[i] : 1.0;
        const double p[3] = { src[i].x - cs[0], src[i].y - cs[1], src[i].z - cs[2] };
        const double q[3] = { dst[i].x - cd[0], dst[i].y - cd[1], dst[i].z - cd[2] };
        for (int a = 0; a < 3; ++a)
            for (int b = 0; b < 3; ++b) {
                S[a][b] += w * p[a] * q[b];
                C[a][b] += w * p[a] * p[b];
            }
    }
    {
        double ev[3], evec[3][3];
        jacobiEigen<3>(C, ev, evec);
        std::sort(ev, ev + 3);
        if (!(ev[2] > 0) || ev[1] < 1e-10 * ev[2]) return false;   // collinear
    }
    const double Sxx = S[0][0], Sxy = S[0][1], Sxz = S[0][2];
    const double Syx = S[1][0], Syy = S[1][1], Syz = S[1][2];
    const double Szx = S[2][0], Szy = S[2][1], Szz = S[2][2];
    double N[4][4] = {
        { Sxx + Syy + Szz, Syz - Szy,        Szx - Sxz,        Sxy - Syx },
        { Syz - Szy,       Sxx - Syy - Szz,  Sxy + Syx,        Szx + Sxz },
        { Szx - Sxz,       Sxy + Syx,       -Sxx + Syy - Szz,  Syz + Szy },
        { Sxy - Syx,       Szx + Sxz,        Syz + Szy,       -Sxx - Syy + Szz },
    };
    double w[4], v[4][4];
    jacobiEigen<4>(N, w, v);
    const int best = int(std::max_element(w, w + 4) - w);
    double q[4] = { v[0][best], v[1][best], v[2][best], v[3][best] };
    const double qn = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    for (double& c : q) c /= qn;
    Rigid3d T;
    quatToR(q, T.R);
    for (int i = 0; i < 3; ++i)
        T.t[i] = cd[i] - (T.R[i][0] * cs[0] + T.R[i][1] * cs[1] + T.R[i][2] * cs[2]);
    out = T;

    double sum = 0;
    if (residuals) residuals->assign(n, 0.0);
    for (size_t i = 0; i < n; ++i) {
        const Vec3d m = T.apply(src[i]);
        const double d = std::sqrt((m.x - dst[i].x) * (m.x - dst[i].x) + (m.y - dst[i].y) * (m.y - dst[i].y)
                                   + (m.z - dst[i].z) * (m.z - dst[i].z));
        if (residuals) (*residuals)[i] = d;
        sum += d * d;
    }
    if (rms) *rms = std::sqrt(sum / double(n));
    return true;
}

// ── kd-tree ──────────────────────────────────────────────────────────────────

KdTree3::KdTree3(const std::vector<Vec3d>& pts) : pts_(pts)
{
    order_.resize(pts.size());
    for (size_t i = 0; i < pts.size(); ++i) order_[i] = int(i);
    nodes_.reserve(pts.size() / 6 + 1);
    if (!pts.empty()) build(0, int(pts.size()));
}

int KdTree3::build(int first, int count)
{
    const int id = int(nodes_.size());
    nodes_.push_back({ 0.0, -1, first, count, -1, -1 });
    if (count <= 12) return id;
    double lo[3] = { 1e300, 1e300, 1e300 }, hi[3] = { -1e300, -1e300, -1e300 };
    for (int i = first; i < first + count; ++i)
        for (int a = 0; a < 3; ++a) {
            const double c = coord(pts_[order_[i]], a);
            lo[a] = std::min(lo[a], c);
            hi[a] = std::max(hi[a], c);
        }
    int axis = 0;
    for (int a = 1; a < 3; ++a)
        if (hi[a] - lo[a] > hi[axis] - lo[axis]) axis = a;
    if (!(hi[axis] > lo[axis])) return id;   // all equal: keep as a leaf
    const int mid = first + count / 2;
    std::nth_element(order_.begin() + first, order_.begin() + mid, order_.begin() + first + count,
                     [&](int a, int b) { return coord(pts_[a], axis) < coord(pts_[b], axis); });
    const double split = coord(pts_[order_[mid]], axis);
    const int l = build(first, mid - first);
    const int r = build(mid, first + count - mid);
    nodes_[id].axis = axis;
    nodes_[id].split = split;
    nodes_[id].left = l;
    nodes_[id].right = r;
    return id;
}

void KdTree3::nn(int ni, const Vec3d& q, double& best, int& bi) const
{
    const Node& n = nodes_[ni];
    if (n.left < 0) {
        for (int i = n.first; i < n.first + n.count; ++i) {
            const Vec3d& p = pts_[order_[i]];
            const double d2 = (p.x - q.x) * (p.x - q.x) + (p.y - q.y) * (p.y - q.y) + (p.z - q.z) * (p.z - q.z);
            if (d2 < best) { best = d2; bi = order_[i]; }
        }
        return;
    }
    const double diff = coord(q, n.axis) - n.split;
    const int nearSide = diff < 0 ? n.left : n.right;
    const int farSide  = diff < 0 ? n.right : n.left;
    nn(nearSide, q, best, bi);
    if (diff * diff < best) nn(farSide, q, best, bi);
}

int KdTree3::nearest(const Vec3d& q, double maxD2, double* d2) const
{
    if (nodes_.empty()) return -1;
    double best = maxD2;
    int bi = -1;
    nn(0, q, best, bi);
    if (d2) *d2 = best;
    return bi;
}

void KdTree3::knnRec(int ni, const Vec3d& q, int k, std::vector<std::pair<double, int>>& heap) const
{
    const Node& n = nodes_[ni];
    if (n.left < 0) {
        for (int i = n.first; i < n.first + n.count; ++i) {
            const Vec3d& p = pts_[order_[i]];
            const double d2 = (p.x - q.x) * (p.x - q.x) + (p.y - q.y) * (p.y - q.y) + (p.z - q.z) * (p.z - q.z);
            if (int(heap.size()) < k) {
                heap.emplace_back(d2, order_[i]);
                std::push_heap(heap.begin(), heap.end());
            } else if (d2 < heap.front().first) {
                std::pop_heap(heap.begin(), heap.end());
                heap.back() = { d2, order_[i] };
                std::push_heap(heap.begin(), heap.end());
            }
        }
        return;
    }
    const double diff = coord(q, n.axis) - n.split;
    knnRec(diff < 0 ? n.left : n.right, q, k, heap);
    if (int(heap.size()) < k || diff * diff < heap.front().first)
        knnRec(diff < 0 ? n.right : n.left, q, k, heap);
}

void KdTree3::knn(const Vec3d& q, int k, std::vector<int>& idx, std::vector<double>& d2) const
{
    idx.clear();
    d2.clear();
    if (nodes_.empty() || k <= 0) return;
    std::vector<std::pair<double, int>> heap;
    heap.reserve(size_t(k));
    knnRec(0, q, k, heap);
    std::sort_heap(heap.begin(), heap.end());
    for (auto& e : heap) { d2.push_back(e.first); idx.push_back(e.second); }
}

double medianSpacing(const std::vector<Vec3d>& pts, const KdTree3& tree)
{
    if (pts.size() < 2) return 0.0;
    const size_t step = std::max<size_t>(1, pts.size() / 2000);
    std::vector<double> d;
    std::vector<int> idx;
    std::vector<double> d2;
    for (size_t i = 0; i < pts.size(); i += step) {
        tree.knn(pts[i], 2, idx, d2);
        if (d2.size() == 2) d.push_back(std::sqrt(d2[1]));
    }
    if (d.empty()) return 0.0;
    std::nth_element(d.begin(), d.begin() + d.size() / 2, d.end());
    return d[d.size() / 2];
}

// ── Generalized-ICP ──────────────────────────────────────────────────────────

namespace {

// Symmetric 3×3 stored as xx, xy, xz, yy, yz, zz.
using Sym3 = std::array<double, 6>;

// The plane-to-plane covariance of every point: the neighbourhood's
// covariance with its eigenvalues replaced by (ε, 1, 1) — a disc along the
// local surface. Points with too few neighbours, or none spread enough to
// define a plane, get the identity (a point-to-point term).
std::vector<Sym3> discCovariances(const std::vector<Vec3d>& pts, const KdTree3& tree, int k, double eps)
{
    std::vector<Sym3> out(pts.size());
    parallelChunks(pts.size(), [&](size_t b, size_t e, int) {
        std::vector<int> idx;
        std::vector<double> d2;
        for (size_t i = b; i < e; ++i) {
            tree.knn(pts[i], k, idx, d2);
            Sym3 c = { 1, 0, 0, 1, 0, 1 };
            if (idx.size() >= 5) {
                double m[3] = {};
                for (int j : idx) { m[0] += pts[j].x; m[1] += pts[j].y; m[2] += pts[j].z; }
                for (double& v : m) v /= double(idx.size());
                double C[3][3] = {};
                for (int j : idx) {
                    const double d[3] = { pts[j].x - m[0], pts[j].y - m[1], pts[j].z - m[2] };
                    for (int a = 0; a < 3; ++a)
                        for (int bb = 0; bb < 3; ++bb) C[a][bb] += d[a] * d[bb];
                }
                double w[3], V[3][3];
                jacobiEigen<3>(C, w, V);
                int order[3] = { 0, 1, 2 };
                std::sort(order, order + 3, [&](int a, int bb) { return w[a] < w[bb]; });
                if (w[order[2]] > 0 && w[order[1]] > 1e-6 * w[order[2]]) {
                    const double lam[3] = { eps, 1.0, 1.0 };   // smallest → normal direction
                    double R[3][3] = {};
                    for (int a = 0; a < 3; ++a)
                        for (int bb = 0; bb < 3; ++bb)
                            for (int s = 0; s < 3; ++s)
                                R[a][bb] += V[a][order[s]] * lam[s] * V[bb][order[s]];
                    c = { R[0][0], R[0][1], R[0][2], R[1][1], R[1][2], R[2][2] };
                }
            }
            out[i] = c;
        }
    });
    return out;
}

struct Accum {
    double H[6][6] = {};
    double g[6]    = {};
    double sumD2   = 0;
    size_t count   = 0;
};

} // namespace

GicpResult gicp(const std::vector<Vec3d>& target, const std::vector<Vec3d>& source,
                const Rigid3d& init, const GicpParams& P, const GicpProgress& progress)
{
    GicpResult res;
    res.T = init;
    if (target.size() < 20 || source.size() < 20) {
        res.error = "Too few points to align (the clouds must overlap)";
        return res;
    }
    if (!(P.maxCorrDist > 0)) {
        res.error = "The correspondence distance must be positive";
        return res;
    }
    const KdTree3 tt(target);
    const KdTree3 ts(source);
    const int k = std::max(5, P.kNeighbours);
    const std::vector<Sym3> covT = discCovariances(target, tt, k, P.planeEpsilon);
    const std::vector<Sym3> covS = discCovariances(source, ts, k, P.planeEpsilon);

    Rigid3d T = init;
    const double dMin = P.minCorrDist > 0 ? std::min(P.minCorrDist, P.maxCorrDist) : P.maxCorrDist / 8.0;
    double d = P.maxCorrDist;
    const unsigned hw = std::max(1u, std::thread::hardware_concurrency());
    for (int stage = 0;; ++stage) {
        const double d2max = d * d;
        bool converged = false;
        for (int it = 0; it < P.maxIterations; ++it) {
            const double (&R)[3][3] = T.R;
            std::vector<Accum> acc(hw);
            const int used = parallelChunks(source.size(), [&](size_t b, size_t e, int wid) {
                Accum& A = acc[size_t(wid)];
                for (size_t i = b; i < e; ++i) {
                    const Vec3d x = T.apply(source[i]);
                    double nd2;
                    const int j = tt.nearest(x, d2max, &nd2);
                    if (j < 0) continue;
                    const Vec3d& q = target[size_t(j)];
                    const double r[3] = { x.x - q.x, x.y - q.y, x.z - q.z };
                    // S = C_q + R C_p Rᵀ
                    const Sym3& cp = covS[i];
                    const double Cp[3][3] = { { cp[0], cp[1], cp[2] }, { cp[1], cp[3], cp[4] }, { cp[2], cp[4], cp[5] } };
                    double RC[3][3] = {}, S[3][3] = {};
                    for (int a = 0; a < 3; ++a)
                        for (int c = 0; c < 3; ++c)
                            for (int s = 0; s < 3; ++s) RC[a][c] += R[a][s] * Cp[s][c];
                    const Sym3& cq = covT[size_t(j)];
                    const double Cq[3][3] = { { cq[0], cq[1], cq[2] }, { cq[1], cq[3], cq[4] }, { cq[2], cq[4], cq[5] } };
                    for (int a = 0; a < 3; ++a)
                        for (int c = 0; c < 3; ++c) {
                            double v = Cq[a][c];
                            for (int s = 0; s < 3; ++s) v += RC[a][s] * R[c][s];
                            S[a][c] = v;
                        }
                    // M = S⁻¹ (cofactors; S is symmetric positive definite).
                    const double c00 = S[1][1] * S[2][2] - S[1][2] * S[2][1];
                    const double c01 = S[1][2] * S[2][0] - S[1][0] * S[2][2];
                    const double c02 = S[1][0] * S[2][1] - S[1][1] * S[2][0];
                    const double det = S[0][0] * c00 + S[0][1] * c01 + S[0][2] * c02;
                    if (!(det > 1e-18)) continue;
                    const double id = 1.0 / det;
                    double M[3][3];
                    M[0][0] = c00 * id;
                    M[0][1] = (S[0][2] * S[2][1] - S[0][1] * S[2][2]) * id;
                    M[0][2] = (S[0][1] * S[1][2] - S[0][2] * S[1][1]) * id;
                    M[1][0] = c01 * id;
                    M[1][1] = (S[0][0] * S[2][2] - S[0][2] * S[2][0]) * id;
                    M[1][2] = (S[0][2] * S[1][0] - S[0][0] * S[1][2]) * id;
                    M[2][0] = c02 * id;
                    M[2][1] = (S[0][1] * S[2][0] - S[0][0] * S[2][1]) * id;
                    M[2][2] = (S[0][0] * S[1][1] - S[0][1] * S[1][0]) * id;
                    // J = [ -[x]× | I ]  (3×6), left perturbation x' = x + ω×x + v.
                    const double J[3][6] = {
                        { 0,     x.z,  -x.y, 1, 0, 0 },
                        { -x.z,  0,     x.x, 0, 1, 0 },
                        { x.y,  -x.x,   0,   0, 0, 1 },
                    };
                    double MJ[3][6] = {}, Mr[3] = {};
                    for (int a = 0; a < 3; ++a) {
                        for (int c = 0; c < 6; ++c)
                            MJ[a][c] = M[a][0] * J[0][c] + M[a][1] * J[1][c] + M[a][2] * J[2][c];
                        Mr[a] = M[a][0] * r[0] + M[a][1] * r[1] + M[a][2] * r[2];
                    }
                    for (int a = 0; a < 6; ++a) {
                        for (int c = a; c < 6; ++c)
                            A.H[a][c] += J[0][a] * MJ[0][c] + J[1][a] * MJ[1][c] + J[2][a] * MJ[2][c];
                        A.g[a] += J[0][a] * Mr[0] + J[1][a] * Mr[1] + J[2][a] * Mr[2];
                    }
                    A.sumD2 += nd2;
                    ++A.count;
                }
            });
            Accum tot;
            for (int w = 0; w < used; ++w) {
                for (int a = 0; a < 6; ++a) {
                    for (int c = a; c < 6; ++c) tot.H[a][c] += acc[size_t(w)].H[a][c];
                    tot.g[a] += acc[size_t(w)].g[a];
                }
                tot.sumD2 += acc[size_t(w)].sumD2;
                tot.count += acc[size_t(w)].count;
            }
            for (int a = 0; a < 6; ++a)
                for (int c = 0; c < a; ++c) tot.H[a][c] = tot.H[c][a];
            ++res.iterations;
            res.correspondences = tot.count;
            res.rms = tot.count ? std::sqrt(tot.sumD2 / double(tot.count)) : 0.0;
            res.fitness = double(tot.count) / double(source.size());
            res.finalCorrDist = d;
            if (tot.count < 30) {
                res.T = T;
                res.error = "Too few correspondences within the distance: improve the coarse alignment "
                            "or increase the correspondence distance";
                return res;
            }
            if (progress && !progress(stage, it, res.rms, res.fitness)) {
                res.T = T;
                res.error = "Cancelled";
                return res;
            }
            double minusG[6], xi[6];
            for (int a = 0; a < 6; ++a) minusG[a] = -tot.g[a];
            if (!solve6(tot.H, minusG, xi)) {
                res.T = T;
                res.error = "The alignment is undetermined (degenerate geometry)";
                return res;
            }
            Rigid3d dT;
            rodrigues(xi, dT.R);
            dT.t[0] = xi[3]; dT.t[1] = xi[4]; dT.t[2] = xi[5];
            T = dT * T;
            orthonormalise(T.R);
            const double dw = std::sqrt(xi[0] * xi[0] + xi[1] * xi[1] + xi[2] * xi[2]);
            const double dv = std::sqrt(xi[3] * xi[3] + xi[4] * xi[4] + xi[5] * xi[5]);
            if (dw < P.epsRotation && dv < P.epsTranslation) { converged = true; break; }
        }
        res.converged = converged;
        if (d <= dMin * 1.0000001) break;
        d = std::max(d * 0.5, dMin);
    }

    // Final statistics at the last distance, with the final transformation.
    {
        const double d2max = res.finalCorrDist * res.finalCorrDist;
        std::vector<double> sum(hw, 0.0);
        std::vector<size_t> cnt(hw, 0);
        const int used = parallelChunks(source.size(), [&](size_t b, size_t e, int wid) {
            for (size_t i = b; i < e; ++i) {
                double nd2;
                if (tt.nearest(T.apply(source[i]), d2max, &nd2) >= 0) { sum[size_t(wid)] += nd2; ++cnt[size_t(wid)]; }
            }
        });
        double s = 0;
        size_t c = 0;
        for (int w = 0; w < used; ++w) { s += sum[size_t(w)]; c += cnt[size_t(w)]; }
        res.correspondences = c;
        res.rms = c ? std::sqrt(s / double(c)) : 0.0;
        res.fitness = double(c) / double(source.size());
    }
    res.T = T;
    res.ok = true;
    return res;
}

// ── Sampling an octree cloud ─────────────────────────────────────────────────

std::vector<Vec3d> sampleCloudBox(const ICloudSource& cloud, const double lo[3], const double hi[3],
                                  size_t budget, const std::atomic<bool>* cancel)
{
    std::vector<Vec3d> out;
    const int n = cloud.nodeCount();
    if (n == 0 || budget == 0) return out;
    auto overlaps = [&](const NodeDesc& nd) {
        for (int a = 0; a < 3; ++a)
            if (nd.bmax[a] < lo[a] || nd.bmin[a] > hi[a]) return false;
        return true;
    };
    // Nodes meeting the box, level by level.
    std::vector<std::vector<int>> levels;
    std::vector<int> cur;
    if (overlaps(cloud.node(0))) cur.push_back(0);
    while (!cur.empty()) {
        levels.push_back(cur);
        std::vector<int> next;
        for (int i : cur)
            for (int c = 0; c < 8; ++c) {
                const int ch = cloud.node(i).childIdx[c];
                if (ch >= 0 && ch < n && overlaps(cloud.node(ch))) next.push_back(ch);
            }
        cur.swap(next);
    }
    // Whole levels while they fit, then a share of the next.
    size_t cum = 0;
    size_t full = 0;
    for (; full < levels.size(); ++full) {
        size_t c = 0;
        for (int i : levels[full]) c += cloud.node(i).pointCount;
        if (cum + c > budget) break;
        cum += c;
    }
    double frac = 0.0;
    if (full < levels.size()) {
        size_t c = 0;
        for (int i : levels[full]) c += cloud.node(i).pointCount;
        frac = c ? double(budget - cum) / double(c) : 0.0;
    }
    out.reserve(std::min(budget, cum + size_t(frac > 0 ? budget - cum : 0)));
    std::vector<Point3f> buf;
    auto take = [&](int i, double f) {
        const uint32_t cnt = cloud.node(i).pointCount;
        if (!cnt) return;
        const Point3f* p = cloud.nodeDataView(i);
        if (!p) {
            if (!cloud.loadNodeData(i, buf)) return;
            p = buf.data();
        }
        double acc = 0.5;
        for (uint32_t k = 0; k < cnt; ++k) {
            if (f < 1.0) {
                acc += f;
                if (acc < 1.0) continue;
                acc -= 1.0;
            }
            if (out.size() >= budget) return;
            const Vec3d v{ p[k].x, p[k].y, p[k].z };
            if (v.x < lo[0] || v.x > hi[0] || v.y < lo[1] || v.y > hi[1] || v.z < lo[2] || v.z > hi[2]) continue;
            out.push_back(v);
        }
    };
    for (size_t L = 0; L < levels.size() && L <= full; ++L) {
        const double f = (L < full) ? 1.0 : frac;
        if (f <= 0) break;
        for (int i : levels[L]) {
            if (cancel && cancel->load(std::memory_order_relaxed)) return {};
            take(i, f);
        }
    }
    return out;
}

// ── Fine alignment of two octree clouds ──────────────────────────────────────

void transformBox(const Rigid3d& T, const double lo[3], const double hi[3], double outLo[3], double outHi[3])
{
    for (int a = 0; a < 3; ++a) { outLo[a] = 1e300; outHi[a] = -1e300; }
    for (int k = 0; k < 8; ++k) {
        const Vec3d p = T.apply({ (k & 1) ? hi[0] : lo[0], (k & 2) ? hi[1] : lo[1], (k & 4) ? hi[2] : lo[2] });
        const double c[3] = { p.x, p.y, p.z };
        for (int a = 0; a < 3; ++a) {
            outLo[a] = std::min(outLo[a], c[a]);
            outHi[a] = std::max(outHi[a], c[a]);
        }
    }
}

FineAlignResult fineAlign(const ICloudSource& ref, const double refOrigin[3],
                          const ICloudSource& mov, const double movOrigin[3],
                          const Rigid3d& initWorld, const FineAlignParams& P,
                          const GicpProgress& progress, const std::atomic<bool>* cancel)
{
    FineAlignResult res;
    res.worldT = initWorld;
    // moving local → reference local under the initial alignment
    const Rigid3d movToRef = Rigid3d::translation(-refOrigin[0], -refOrigin[1], -refOrigin[2]) * initWorld
                           * Rigid3d::translation(movOrigin[0], movOrigin[1], movOrigin[2]);

    // ── The overlap, in the reference frame ──────────────────────────────────
    double rLo[3], rHi[3], mLo[3], mHi[3], mbLo[3], mbHi[3];
    for (int a = 0; a < 3; ++a) {
        rLo[a] = ref.globalBmin()[a]; rHi[a] = ref.globalBmax()[a];
        mbLo[a] = mov.globalBmin()[a]; mbHi[a] = mov.globalBmax()[a];
    }
    transformBox(movToRef, mbLo, mbHi, mLo, mHi);
    double size = 0;
    for (int a = 0; a < 3; ++a) size = std::max(size, std::min(rHi[a], mHi[a]) - std::max(rLo[a], mLo[a]));
    const double margin = P.maxCorrDist > 0 ? P.maxCorrDist : std::max(0.02 * size, 3.0 * P.coarseRms);
    double oLo[3], oHi[3];
    for (int a = 0; a < 3; ++a) {
        oLo[a] = std::max(rLo[a], mLo[a]) - margin;
        oHi[a] = std::min(rHi[a], mHi[a]) + margin;
        if (!(oLo[a] < oHi[a])) {
            res.error = "The two clouds do not overlap under the current alignment: align them coarsely first";
            return res;
        }
    }

    // ── Samples of the overlap ───────────────────────────────────────────────
    std::vector<Vec3d> rs = sampleCloudBox(ref, oLo, oHi, P.refSamples, cancel);
    double qLo[3], qHi[3];
    transformBox(movToRef.inverse(), oLo, oHi, qLo, qHi);
    std::vector<Vec3d> ms = sampleCloudBox(mov, qLo, qHi, P.movSamples, cancel);
    if (cancel && cancel->load()) { res.error = "Cancelled"; return res; }
    res.refPoints = rs.size();
    res.movPoints = ms.size();
    if (rs.size() < 100 || ms.size() < 100) {
        res.error = "Too few points in the overlap of the two clouds: align them coarsely first";
        return res;
    }
    // Centre both samples (precision, and a well-conditioned rotation).
    auto centre = [](std::vector<Vec3d>& v) {
        double c[3] = {};
        for (const Vec3d& p : v) { c[0] += p.x; c[1] += p.y; c[2] += p.z; }
        for (double& x : c) x /= double(v.size());
        for (Vec3d& p : v) { p.x -= c[0]; p.y -= c[1]; p.z -= c[2]; }
        return Vec3d{ c[0], c[1], c[2] };
    };
    const Vec3d cr = centre(rs), cm = centre(ms);
    const Rigid3d init = Rigid3d::translation(-cr.x, -cr.y, -cr.z) * movToRef * Rigid3d::translation(cm.x, cm.y, cm.z);

    // ── Distances: from the coarse residual and the point spacing ────────────
    {
        KdTree3 tr(rs);
        res.spacing = medianSpacing(rs, tr);
    }
    GicpParams gp;
    gp.maxIterations = P.maxIterations;
    const double s = std::max(res.spacing, 1e-6);
    gp.maxCorrDist = P.maxCorrDist > 0 ? P.maxCorrDist : std::max({ 3.0 * P.coarseRms, 10.0 * s, 0.01 * size });
    gp.minCorrDist = std::min(gp.maxCorrDist, std::max(3.0 * s, gp.maxCorrDist / 16.0));

    res.gicp = gicp(rs, ms, init, gp, progress);
    if (!res.gicp.ok) { res.error = res.gicp.error; return res; }
    res.worldT = Rigid3d::translation(refOrigin[0], refOrigin[1], refOrigin[2])
               * Rigid3d::translation(cr.x, cr.y, cr.z) * res.gicp.T
               * Rigid3d::translation(-cm.x, -cm.y, -cm.z)
               * Rigid3d::translation(-movOrigin[0], -movOrigin[1], -movOrigin[2]);
    res.ok = true;
    return res;
}
