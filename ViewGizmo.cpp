#include "ViewGizmo.h"
#include <QFont>
#include <QMouseEvent>
#include <QPainter>
#include <QRegion>
#include <algorithm>
#include <cmath>
#include <functional>
#include <vector>

namespace {

constexpr int    kSize    = 150;     // widget edge, px
constexpr double kRingR   = 44.0;    // ring radius
constexpr double kAxisLen = 57.0;    // centre → arrow tip
constexpr double kTipR    = 9.0;     // arrow-tip handle radius
constexpr double kRingTol = 7.0;     // grab distance to a ring
constexpr double kAxisTol = 6.0;     // … to an arrow shaft
constexpr int    kRingSeg = 96;
constexpr double kPi      = 3.14159265358979323846;

const QColor kAxisColor[3] = { QColor(229, 72, 77), QColor(63, 185, 80), QColor(68, 147, 248) };
const char*  kAxisName[3]  = { "X", "Y", "Z" };
// The ring about axis k lies in the plane of the other two.
const char*  kPlaneName[3] = { "YZ", "XZ", "XY" };

double dot3(const double a[3], const double b[3]) { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }

QColor withAlpha(QColor c, int a) { c.setAlpha(a); return c; }

} // namespace

ViewGizmo::ViewGizmo(QWidget* parent) : QWidget(parent)
{
    setFixedSize(kSize, kSize);
    setMouseTracking(true);
    setFocusPolicy(Qt::NoFocus);
    setAttribute(Qt::WA_NoSystemBackground, true);
    setAttribute(Qt::WA_TranslucentBackground, true);
    setMask(QRegion(rect(), QRegion::Ellipse));   // outside the disc: click-through
}

void ViewGizmo::setView(const double r[3], const double u[3], const double d[3])
{
    for (int i = 0; i < 3; ++i) { r_[i] = r[i]; u_[i] = u[i]; d_[i] = d[i]; }
    update();
}

QPointF ViewGizmo::project(const double v[3], double len, double* depth) const
{
    if (depth) *depth = dot3(v, d_);
    return { kSize * 0.5 + len * dot3(v, r_), kSize * 0.5 - len * dot3(v, u_) };
}

// e1 × e2 = the axis, so θ grows counter-clockwise seen from +axis.
void ViewGizmo::ringBasis(int axis, double e1[3], double e2[3])
{
    for (int i = 0; i < 3; ++i) { e1[i] = 0; e2[i] = 0; }
    e1[(axis + 1) % 3] = 1;
    e2[(axis + 2) % 3] = 1;
}

// ── Hit test ─────────────────────────────────────────────────────────────────

ViewGizmo::Hit ViewGizmo::hitTest(const QPointF& p) const
{
    Hit best;
    double bestScore = 1e9;
    auto consider = [&](const Hit& h, double dist, double tol, double depth) {
        if (dist > tol) return;
        // The nearer to the cursor wins; on a near tie, the one in front.
        const double score = dist - depth * 1.5;
        if (score < bestScore) { bestScore = score; best = h; }
    };

    const QPointF c(kSize * 0.5, kSize * 0.5);

    for (int k = 0; k < 3; ++k) {
        double a[3] = { 0, 0, 0 }; a[k] = 1;
        double depth = 0;
        const QPointF tip = project(a, kAxisLen, &depth);

        Hit h; h.kind = Kind::Move; h.axis = k;
        // Tip handle: a generous target, and the one double-click acts on.
        const double dTip = std::hypot(p.x() - tip.x(), p.y() - tip.y());
        Hit ht = h; ht.tip = true;
        consider(ht, dTip, kTipR + 3, depth + 1.0);

        // Shaft: distance to the segment centre → tip.
        const QPointF s = tip - c;
        const double  len2 = s.x()*s.x() + s.y()*s.y();
        double t = len2 > 1e-9 ? ((p.x()-c.x())*s.x() + (p.y()-c.y())*s.y()) / len2 : 0.0;
        t = std::clamp(t, 0.0, 1.0);
        const QPointF q = c + s * t;
        consider(h, std::hypot(p.x() - q.x(), p.y() - q.y()), kAxisTol, depth);
    }

    for (int k = 0; k < 3; ++k) {
        double e1[3], e2[3];
        ringBasis(k, e1, e2);
        double nearest = 1e9, nearestTheta = 0, nearestDepth = 0;
        for (int i = 0; i < 360; ++i) {
            const double th = 2 * kPi * i / 360.0;
            const double q[3] = { std::cos(th)*e1[0] + std::sin(th)*e2[0],
                                  std::cos(th)*e1[1] + std::sin(th)*e2[1],
                                  std::cos(th)*e1[2] + std::sin(th)*e2[2] };
            double depth = 0;
            const QPointF sp = project(q, kRingR, &depth);
            const double dist = std::hypot(p.x() - sp.x(), p.y() - sp.y());
            if (dist < nearest) { nearest = dist; nearestTheta = th; nearestDepth = depth; }
        }
        Hit h; h.kind = Kind::Rotate; h.axis = k; h.theta = nearestTheta;
        consider(h, nearest, kRingTol, nearestDepth);
    }
    return best;
}

QString ViewGizmo::describe(const Hit& h) const
{
    switch (h.kind) {
        case Kind::Rotate:
            return QString("Rotate in plane %1  (around %2)").arg(kPlaneName[h.axis], kAxisName[h.axis]);
        case Kind::Move:
            return h.tip ? QString("Move along %1  ·  double-click: look along %1").arg(kAxisName[h.axis])
                         : QString("Move along %1").arg(kAxisName[h.axis]);
        case Kind::None: break;
    }
    return {};
}

// ── Painting ─────────────────────────────────────────────────────────────────

void ViewGizmo::paintEvent(QPaintEvent*)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);

    p.setPen(QPen(QColor(255, 255, 255, 40), 1));
    p.setBrush(QColor(18, 18, 22, 120));
    p.drawEllipse(QRectF(1.5, 1.5, kSize - 3.0, kSize - 3.0));

    const Hit& active = dragging_ ? drag_ : hover_;
    const QPointF c(kSize * 0.5, kSize * 0.5);

    struct Item { double depth; std::function<void()> draw; };
    std::vector<Item> items;

    // Rings, as short segments so the near half can be drawn over the far one.
    for (int k = 0; k < 3; ++k) {
        double e1[3], e2[3];
        ringBasis(k, e1, e2);
        const bool on = active.kind == Kind::Rotate && active.axis == k;
        for (int i = 0; i < kRingSeg; ++i) {
            const double a0 = 2 * kPi * i / kRingSeg, a1 = 2 * kPi * (i + 1) / kRingSeg;
            auto pt = [&](double th, double* depth) {
                const double q[3] = { std::cos(th)*e1[0] + std::sin(th)*e2[0],
                                      std::cos(th)*e1[1] + std::sin(th)*e2[1],
                                      std::cos(th)*e1[2] + std::sin(th)*e2[2] };
                return project(q, kRingR, depth);
            };
            double dm = 0, d0 = 0, d1 = 0;
            const QPointF p0 = pt(a0, &d0), p1 = pt(a1, &d1);
            pt((a0 + a1) * 0.5, &dm);
            items.push_back({ dm, [&p, p0, p1, dm, on, k]() {
                const int alpha = on ? 255 : (dm > 0 ? 190 : 70);
                p.setPen(QPen(withAlpha(on ? kAxisColor[k].lighter(140) : kAxisColor[k], alpha),
                              on ? 3.6 : 2.0, Qt::SolidLine, Qt::RoundCap));
                p.drawLine(p0, p1);
            }});
        }
    }

    // Axes: a faint stub on the negative side, shaft and handle on the positive.
    QFont f = font();
    f.setBold(true);
    f.setPixelSize(11);
    for (int k = 0; k < 3; ++k) {
        double a[3] = { 0, 0, 0 }; a[k] = 1;
        double depth = 0;
        const QPointF tip  = project(a, kAxisLen, &depth);
        const QPointF stub = c - (tip - c) * 0.30;
        const bool on = active.kind == Kind::Move && active.axis == k;
        items.push_back({ depth, [&p, c, tip, stub, depth, on, k, f]() {
            const int alpha = on ? 255 : (depth > -0.1 ? 235 : 120);
            const QColor col = withAlpha(on ? kAxisColor[k].lighter(140) : kAxisColor[k], alpha);
            p.setPen(QPen(withAlpha(kAxisColor[k], 90), 1.5, Qt::SolidLine, Qt::RoundCap));
            p.drawLine(c, stub);
            p.setPen(QPen(col, on ? 3.2 : 2.4, Qt::SolidLine, Qt::RoundCap));
            p.drawLine(c, tip);
            p.setBrush(col);
            p.setPen(QPen(QColor(0, 0, 0, 120), 1));
            p.drawEllipse(tip, kTipR, kTipR);
            p.setPen(QColor(255, 255, 255, alpha));
            p.setFont(f);
            p.drawText(QRectF(tip.x() - kTipR, tip.y() - kTipR, 2 * kTipR, 2 * kTipR),
                       Qt::AlignCenter, kAxisName[k]);
        }});
    }

    std::stable_sort(items.begin(), items.end(),
                     [](const Item& a, const Item& b) { return a.depth < b.depth; });
    for (const Item& it : items) it.draw();

    // Centre dot, then what the cursor is on.
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(255, 255, 255, 150));
    p.drawEllipse(c, 2.5, 2.5);

    const QString cap = describe(active);
    if (!cap.isEmpty()) {
        QFont cf = font();
        cf.setPixelSize(9);
        p.setFont(cf);
        p.setPen(QColor(255, 255, 255, 230));
        p.drawText(QRectF(14, kSize - 24, kSize - 28, 14), Qt::AlignCenter,
                   p.fontMetrics().elidedText(cap, Qt::ElideRight, kSize - 28));
    }
}

// ── Mouse ────────────────────────────────────────────────────────────────────

void ViewGizmo::mousePressEvent(QMouseEvent* e)
{
    if (e->button() != Qt::LeftButton) { e->ignore(); return; }
    const Hit h = hitTest(e->position());
    if (h.kind == Kind::None) { e->ignore(); return; }
    drag_     = h;
    dragging_ = true;
    started_  = false;
    last_     = e->position();
    e->accept();
    update();
}

void ViewGizmo::mouseMoveEvent(QMouseEvent* e)
{
    if (!dragging_) {
        const Hit h = hitTest(e->position());
        if (h.kind != hover_.kind || h.axis != hover_.axis || h.tip != hover_.tip) {
            hover_ = h;
            setCursor(h.kind == Kind::None ? Qt::ArrowCursor : Qt::PointingHandCursor);
            update();
        }
        e->ignore();
        return;
    }

    const QPointF dp = e->position() - last_;
    if (dp.x() == 0 && dp.y() == 0) return;
    last_ = e->position();
    if (!started_) { started_ = true; emit dragStarted(); }

    if (drag_.kind == Kind::Rotate) {
        // The ring point under the cursor moves along the ring's tangent when
        // the scene turns by dθ; dθ is what makes it follow the mouse. The
        // tangent is read from the CURRENT view, which the owner has updated
        // after every request.
        double e1[3], e2[3];
        ringBasis(drag_.axis, e1, e2);
        const double ct = std::cos(drag_.theta), st = std::sin(drag_.theta);
        const double t[3] = { -st*e1[0] + ct*e2[0], -st*e1[1] + ct*e2[1], -st*e1[2] + ct*e2[2] };
        const double tsx =  dot3(t, r_), tsy = -dot3(t, u_);
        // A ring seen edge-on has almost no screen motion along its tangent:
        // the floor keeps one pixel from turning the scene by a huge angle.
        const double denom = kRingR * std::max(tsx*tsx + tsy*tsy, 0.09);
        const double dth = (dp.x() * tsx + dp.y() * tsy) / denom;
        // The grabbed ring point is fixed in the world: it keeps its angle while
        // the scene turns under it, so theta stays as it was at the press.
        emit rotateRequested(drag_.axis, dth);
    } else {
        double a[3] = { 0, 0, 0 }; a[drag_.axis] = 1;
        const double asx = dot3(a, r_), asy = -dot3(a, u_);
        const double denom = std::max(asx*asx + asy*asy, 0.09);
        emit translateRequested(drag_.axis, (dp.x() * asx + dp.y() * asy) / denom);
    }
    update();
}

void ViewGizmo::mouseReleaseEvent(QMouseEvent* e)
{
    if (!dragging_ || e->button() != Qt::LeftButton) { e->ignore(); return; }
    dragging_ = false;
    if (started_) emit dragFinished();
    started_ = false;
    hover_ = hitTest(e->position());
    update();
}

void ViewGizmo::mouseDoubleClickEvent(QMouseEvent* e)
{
    const Hit h = hitTest(e->position());
    if (e->button() == Qt::LeftButton && h.kind == Kind::Move && h.tip) {
        emit alignRequested(h.axis);
        e->accept();
        return;
    }
    e->ignore();
}

void ViewGizmo::leaveEvent(QEvent*)
{
    if (dragging_) return;
    hover_ = {};
    setCursor(Qt::ArrowCursor);
    update();
}
