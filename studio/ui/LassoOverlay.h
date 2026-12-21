#pragma once
#include <QWidget>
#include <QPoint>
#include <vector>
#include <functional>

// ── LassoOverlay ──────────────────────────────────────────────────────────────
//   Transparent Qt overlay placed ON TOP of the QVTKOpenGLNativeWidget.
//
//   It captures the lasso polygon entirely through Qt's mouse events (a single,
//   ordered event source) and draws the rubber-band with QPainter via a DEFERRED
//   update() — never a synchronous VTK Render(). This avoids the macOS failure
//   where rendering the cloud inside a mouse-move handler pumped the Cocoa run
//   loop, re-entered the move handler with stale positions, and interleaved a
//   second trace into the polygon (self-intersecting "ladder" → selects nothing).
//
//   When inactive the overlay is transparent to mouse events, so the VTK widget
//   underneath receives them for normal trackball navigation.
class LassoOverlay : public QWidget
{
    Q_OBJECT
public:
    explicit LassoOverlay(QWidget* parent = nullptr);

    void setActive(bool on);
    bool isActive() const { return active_; }

    // Invoked on mouse release with the captured polygon (widget-logical coords,
    // origin top-left, y from top) and the keyboard modifiers held at PRESS time
    // (not release), so Add/Subtract mode is determined at gesture start.
    // Not called for polygons with < 3 points.
    std::function<void(const std::vector<QPoint>&, Qt::KeyboardModifiers)> onLassoComplete;

protected:
    void paintEvent(QPaintEvent*)        override;
    void mousePressEvent(QMouseEvent*)   override;
    void mouseMoveEvent(QMouseEvent*)    override;
    void mouseReleaseEvent(QMouseEvent*) override;

private:
    bool                  active_    = false;
    bool                  dragging_  = false;
    std::vector<QPoint>   points_;
    Qt::KeyboardModifiers pressMods_ = Qt::NoModifier;
};
