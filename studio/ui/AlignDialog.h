#pragma once
#include "Registration.h"
#include <QColor>
#include <QDialog>
#include <QFutureWatcher>
#include <QString>
#include <QWidget>
#include <atomic>
#include <memory>
#include <vector>
#include <vtkSmartPointer.h>

class ICloudSource;
class LodManager;
class PointCloudInteractorStyle;
class QVTKOpenGLNativeWidget;
class vtkGenericOpenGLRenderWindow;
class vtkRenderer;
class QTimer;
class QLabel;
class QTableWidget;
class QPushButton;
class QDoubleSpinBox;
class QSpinBox;
class QPlainTextEdit;
class QStackedWidget;
class QRadioButton;
class QCheckBox;
class QDialogButtonBox;
class ViewGizmo;

// ── AlignView ────────────────────────────────────────────────────────────────
//   One 3-D view of the alignment window: its own renderer and trackball, one
//   LodManager per cloud drawn in it (a cloud can be placed by a matrix), and
//   numbered markers painted on top by Qt. A click (press and release on the
//   same spot) picks the nearest drawn point and reports it in the view's
//   scene frame.
class AlignView : public QWidget
{
    Q_OBJECT
public:
    struct Marker {
        Vec3d   pos;          // scene frame
        QString label;
        QColor  colour;
    };

    explicit AlignView(const QString& title, QWidget* parent = nullptr);
    ~AlignView() override;

    // The view draws `cloud` (not owned) with its own LOD; returns its manager.
    LodManager* addCloud(ICloudSource* cloud, int64_t budget);
    void setSceneBounds(const double b[6]);   // everything drawn, for clipping and fitting
    void fitCamera();
    void refresh();                           // re-evaluate the LOD and render
    void setMarkers(std::vector<Marker> m);
    void setPicking(bool on) { picking_ = on; }

signals:
    void picked(double x, double y, double z);

protected:
    bool eventFilter(QObject* o, QEvent* e) override;

private:
    class MarkerLayer;
    void onInteracting();
    void onStill();
    void pickAt(const QPoint& p);
    void placeViewGizmo();
    void syncViewGizmo();
    void rotateViewAbout(int axis, double radians);
    void moveViewAlong(int axis, double pixels);
    void lookAlongAxis(int axis);

    QLabel*                                       title_ = nullptr;
    QVTKOpenGLNativeWidget*                       vtk_   = nullptr;
    ViewGizmo*                                    gizmo_ = nullptr;
    vtkSmartPointer<vtkGenericOpenGLRenderWindow> win_;
    vtkSmartPointer<vtkRenderer>                  ren_;
    vtkSmartPointer<PointCloudInteractorStyle>    style_;
    std::vector<std::unique_ptr<LodManager>>      mgrs_;
    MarkerLayer*                                  layer_ = nullptr;
    QTimer*                                       still_ = nullptr;
    unsigned long                                 cameraObserverTag_ = 0;
    std::vector<Marker>                           markers_;
    double                                        bounds_[6] = { 0, 1, 0, 1, 0, 1 };
    bool                                          fitted_  = false;
    bool                                          picking_ = false;
    QPoint                                        pressAt_;
    bool                                          pressed_ = false;
};

// ── AlignDialog ──────────────────────────────────────────────────────────────
//   Aligns an imported cloud (moving) onto the open one (reference) with a
//   rigid transformation: coarse from homologous point pairs picked in two
//   side-by-side views, fine with G-ICP, checked in an overlay of the two.
//   transform() maps MOVING world coordinates to REFERENCE world coordinates
//   — what the append takes.
class AlignDialog : public QDialog
{
    Q_OBJECT
public:
    AlignDialog(ICloudSource* ref, const double refOrigin[3], const QString& refName,
                std::unique_ptr<ICloudSource> moving, const double movOrigin[3], const QString& movName,
                QWidget* parent = nullptr);
    ~AlignDialog() override;

    Rigid3d transform() const { return T_; }
    // Homologous pairs from / to a text file: one pair per line,
    // "rx ry rz  mx my mz" in world coordinates (reference, then data to align).
    bool loadPairs(const QString& path, QString* error);
    bool savePairs(const QString& path, QString* error) const;
    // A short account of how the alignment was obtained (for the status bar).
    QString summary() const { return summary_; }

protected:
    void reject() override;
    void accept() override;
    void keyPressEvent(QKeyEvent* e) override;

private:
    struct Pair {
        bool  hasRef = false, hasMov = false;
        Vec3d ref, mov;   // world coordinates
    };

    void buildUi(const QString& refName, const QString& movName);
    void onRefPicked(double x, double y, double z);
    void onMovPicked(double x, double y, double z);
    void onAlignPairs();
    void onRunFine();
    void onFineFinished();
    void onReset();
    void deleteSelectedPairs();
    void setMode(bool overlay);
    void setTransform(const Rigid3d& T, const QString& how);
    void updatePairs();          // table, markers, buttons
    void updateOverlay();        // the moving cloud's placement in the overlay view
    void updateColours();
    void setBusy(bool busy);
    int  completePairs() const;
    Vec3d movCentreWorld() const;

    ICloudSource*                 ref_;
    std::unique_ptr<ICloudSource> mov_;
    double                        refO_[3], movO_[3];
    Rigid3d                       T_, T0_;
    double                        coarseRms_ = 0;
    bool                          aligned_   = false;
    QString                       summary_;
    std::vector<Pair>             pairs_;

    AlignView*       refView_  = nullptr;
    AlignView*       movView_  = nullptr;
    AlignView*       overView_ = nullptr;
    LodManager*      overRef_  = nullptr;
    LodManager*      overMov_  = nullptr;
    QStackedWidget*  stack_    = nullptr;
    QRadioButton*    pairsMode_ = nullptr;
    QRadioButton*    overlayMode_ = nullptr;
    QCheckBox*       trueColours_ = nullptr;
    QTableWidget*    table_    = nullptr;
    QPushButton*     delBtn_   = nullptr;
    QPushButton*     clearBtn_ = nullptr;
    QPushButton*     loadBtn_  = nullptr;
    QPushButton*     saveBtn_  = nullptr;
    QPushButton*     coarseBtn_ = nullptr;
    QLabel*          coarseInfo_ = nullptr;
    QDoubleSpinBox*  distSpin_ = nullptr;
    QSpinBox*        sampleSpin_ = nullptr;
    QPushButton*     fineBtn_  = nullptr;
    QPushButton*     cancelFineBtn_ = nullptr;
    QLabel*          fineInfo_ = nullptr;
    QLabel*          resultInfo_ = nullptr;
    QPlainTextEdit*  matrixText_ = nullptr;
    QPushButton*     resetBtn_ = nullptr;
    QDialogButtonBox* buttons_ = nullptr;

    QFutureWatcher<FineAlignResult> fineWatch_;
    std::atomic<bool>               fineCancel_{false};
    std::shared_ptr<std::atomic<bool>> alive_;   // progress posts check it
};
