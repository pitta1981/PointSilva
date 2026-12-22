#include "RigidTransform.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <numbers>
#include <sstream>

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
    return std::acos(c) * 180.0 / std::numbers::pi;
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
