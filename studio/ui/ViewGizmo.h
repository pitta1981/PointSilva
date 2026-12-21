#pragma once
#include <QPointF>
#include <QString>
#include <QWidget>

// ─────────────────────────────────────────────────────────────────────────────
//  ViewGizmo — orbit / pan tool drawn in a corner of the 3-D view
// ─────────────────────────────────────────────────────────────────────────────
//
//   A small overlay showing the world axes as the camera sees them:
//
//     ring   one per plane (XY, XZ, YZ). Dragging along a ring rotates the
//            view in that plane, i.e. around the axis perpendicular to it.
//     arrow  one per axis. Dragging it moves the view along that axis.
//            Double-click on its tip looks along the axis.
//
//   Both behave like grabbing the scene: the point under the cursor follows
//   the mouse. The gizmo only turns mouse movement into requests; the owner
//   moves the camera and calls setView() back, so the gizmo is always
//   drawn from the camera it controls — also when that is moved by the mouse
//   elsewhere in the view.
//
//   Pure Qt, no VTK. Only the round area of the widget takes mouse events;
//   outside it they reach the 3-D view underneath.
class ViewGizmo : public QWidget {
    Q_OBJECT
public:
    explicit ViewGizmo(QWidget* parent = nullptr);

    // Camera frame in world coordinates: right, up, and the direction pointing
    // from the scene towards the viewer. Unit vectors.
    void setView(const double right[3], const double up[3], const double toViewer[3]);

signals:
    void dragStarted();                      // once per gesture, before anything moves
    // Rotate the SCENE by `radians` about world axis `axis` (0=X 1=Y 2=Z),
    // right-hand rule, through the camera's focal point.
    void rotateRequested(int axis, double radians);
    // Move the scene along `axis` by `pixels`: screen pixels of the main view,
    // as if the axis lay in the screen plane (the owner knows the scale).
    void translateRequested(int axis, double pixels);
    void alignRequested(int axis);           // look at the scene from +axis
    void dragFinished();

protected:
    void paintEvent(QPaintEvent*)              override;
    void mousePressEvent(QMouseEvent*)         override;
    void mouseMoveEvent(QMouseEvent*)          override;
    void mouseReleaseEvent(QMouseEvent*)       override;
    void mouseDoubleClickEvent(QMouseEvent*)   override;
    void leaveEvent(QEvent*)                   override;

private:
    enum class Kind { None, Rotate, Move };
    struct Hit { Kind kind = Kind::None; int axis = 0; double theta = 0; bool tip = false; };

    Hit     hitTest(const QPointF& p) const;
    QString describe(const Hit& h) const;

    // Unit vector → offset from the gizmo centre, in pixels, and its depth
    // (positive = towards the viewer).
    QPointF project(const double v[3], double len, double* depth = nullptr) const;
    static void ringBasis(int axis, double e1[3], double e2[3]);

    double r_[3] = { 1, 0, 0 };
    double u_[3] = { 0, 0, 1 };
    double d_[3] = { 0, -1, 0 };

    Hit     hover_;
    Hit     drag_;
    bool    dragging_ = false;
    bool    started_  = false;   // dragStarted() emitted for this gesture
    QPointF last_;
};
