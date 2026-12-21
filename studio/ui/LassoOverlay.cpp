#include "LassoOverlay.h"
#include <QPainter>
#include <QPen>
#include <QPolygon>
#include <QMouseEvent>

LassoOverlay::LassoOverlay(QWidget* parent)
    : QWidget(parent)
{
    // Transparent, click-through by default (inactive). Composites correctly on
    // top of QVTKOpenGLNativeWidget (a QOpenGLWidget rendered into an FBO).
    setAttribute(Qt::WA_TransparentForMouseEvents, true);
    setAttribute(Qt::WA_NoSystemBackground,        true);
    setAttribute(Qt::WA_TranslucentBackground,     true);
    setFocusPolicy(Qt::NoFocus);
}

void LassoOverlay::setActive(bool on)
{
    active_   = on;
    dragging_ = false;
    points_.clear();
    setAttribute(Qt::WA_TransparentForMouseEvents, !on);
    if (on) raise();
    update();
}

void LassoOverlay::paintEvent(QPaintEvent*)
{
    if (!active_ || points_.size() < 2) return;

    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing, true);
    p.setPen(QPen(QColor(255, 230, 0), 1.5));   // yellow rubber-band

    QPolygon poly;
    for (const QPoint& pt : points_) poly << pt;
    p.drawPolyline(poly);
    if (points_.size() >= 3)
        p.drawLine(points_.back(), points_.front());   // close the loop
}

void LassoOverlay::mousePressEvent(QMouseEvent* e)
{
    if (!active_ || e->button() != Qt::LeftButton) { QWidget::mousePressEvent(e); return; }
    dragging_  = true;
    pressMods_ = e->modifiers();   // capture Shift/Alt at gesture start
    points_.clear();
    points_.push_back(e->pos());
    update();
}

void LassoOverlay::mouseMoveEvent(QMouseEvent* e)
{
    if (!active_ || !dragging_) { QWidget::mouseMoveEvent(e); return; }
    const QPoint p = e->pos();
    // Add a vertex only after a small move, to keep the polygon compact.
    if (points_.empty() || (p - points_.back()).manhattanLength() >= 2) {
        points_.push_back(p);
        update();   // DEFERRED repaint — no synchronous render, no re-entrancy
    }
}

void LassoOverlay::mouseReleaseEvent(QMouseEvent* e)
{
    if (!active_ || e->button() != Qt::LeftButton) { QWidget::mouseReleaseEvent(e); return; }
    dragging_ = false;

    std::vector<QPoint> result;
    if (points_.size() >= 3) result = points_;
    points_.clear();
    update();

    if (!result.empty() && onLassoComplete)
        onLassoComplete(result, pressMods_);
}
