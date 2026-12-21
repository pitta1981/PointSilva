#pragma once
#include <QDialog>
#include <QElapsedTimer>
#include <QMutex>
#include <QPointF>
#include <QString>
#include <QStringList>
#include <QTimer>
#include <QVector>
#include <QWidget>
#include <atomic>
#include <functional>
#include <random>

class QLabel;
class QProgressBar;
class QPushButton;

// ─────────────────────────────────────────────────────────────────────────────
//  FlowProgressDialog — "the app is working, it is not dead"
// ─────────────────────────────────────────────────────────────────────────────
//
//   A long import has stretches in which nothing measurable advances: reading
//   file headers (E57 XML and embedded images), the planning pass of a
//   streaming build, writing the octree after the last point is read. A bar
//   that sits at 0% for ten seconds reads as a hang. This dialog shows what the
//   work actually is — yellow points flowing along curves into the green nodes
//   of an octree, and up the tree to its root — and an indeterminate bar when
//   the work has no percentage, so there is always something moving.
//
//   The animation is driven by a timer on the UI thread, so it only runs while
//   the event loop does: callers keep the heavy work on a worker thread and
//   pump events (as the importers' progress loops already do), or use
//   runWithFlow() below for work that has no loop of its own.

// The animated picture on its own (also usable embedded elsewhere).
class FlowAnimationWidget : public QWidget
{
public:
    explicit FlowAnimationWidget(QWidget* parent = nullptr);
    QSize sizeHint() const override { return {440, 150}; }
    QSize minimumSizeHint() const override { return {320, 110}; }

protected:
    void paintEvent(QPaintEvent*) override;
    void showEvent(QShowEvent*) override;
    void hideEvent(QHideEvent*) override;

private:
    struct Node  { QPointF pos; int parent = -1; int level = 0; float pulse = 0.f; };
    struct Point { QPointF pos; int leaf = 0; float phase = 0.f; };
    struct Particle {
        QPointF a, c1, c2, b;        // current segment (cubic Bezier; c1/c2 == ends = a line)
        float   u = 0.f;             // progress along the segment, 0..1
        float   speed = 1.f;         // segments per second
        int     dest = 0;            // node the segment ends in
        int     hops = 0;            // segments completed so far
        QVector<QPointF> trail;
    };

    void   layout();
    void   advance(float dt);
    void   spawn();
    QPointF bezier(const Particle& p, float u) const;

    QVector<Node>     nodes_;
    QVector<Point>    points_;
    QVector<Particle> particles_;
    QRectF            area_;
    QTimer            timer_;
    QElapsedTimer     clock_;
    qint64            lastNs_   = 0;
    double            spawnDebt_ = 0.0;
    double            time_     = 0.0;
    std::mt19937      rng_{12345};
};

class FlowProgressDialog : public QDialog
{
public:
    explicit FlowProgressDialog(const QString& title, QWidget* parent = nullptr);

    // QProgressDialog-compatible surface, so call sites change by type name.
    void setLabelText(const QString& text);
    // 0..100; a negative value means "no percentage yet" (moving bar).
    void setValue(int percent);
    // Points done of total: a percentage while reading, "no percentage" (the
    // moving bar) before the first point and once every point has been read —
    // the work that follows (building and writing the octree) has no count.
    void setProgress(long long done, long long total);
    // A process in several phases shows a second bar: this one is the whole
    // import, the one above (setValue / setProgress) is the current phase. The
    // second bar appears on the first call. 0..100.
    void setOverall(int percent);
    bool wasCanceled() const { return canceled_; }

    // Work that cannot be interrupted (reading headers) hides the button.
    void setCancelEnabled(bool on);

    void reject() override;   // Esc / the button: flags it, hides, never deletes
    void showEvent(QShowEvent*) override;

private:
    QLabel*              label_  = nullptr;
    QProgressBar*        bar_    = nullptr;       // current phase
    QProgressBar*        overallBar_ = nullptr;   // whole process (hidden until used)
    QLabel*              overallLabel_ = nullptr;
    QPushButton*         cancel_ = nullptr;
    FlowAnimationWidget* anim_   = nullptr;
    bool                 canceled_ = false;
    bool                 busy_     = false;
};

// Runs `work` on a worker thread while the UI stays alive. If it takes longer
// than `showAfterMs` a FlowProgressDialog with `label` appears (so a 5 ms
// header read does not flash a window); it closes when the work returns.
// `work` must not touch widgets. Blocks (in a nested event loop) until done.
//
// `stage`, when given, is a "done of total" counter the work advances (from its
// threads): the dialog's phase bar follows it, and — when `overallSpan` > 0 —
// the overall bar shows that stage as the first `overallSpan` percent of the
// whole operation (the import dialog that follows continues from there, see
// ImportProgress). Without `stage` the phase bar just moves.
// Share of the whole import (percent) given to reading the file headers, which
// has a dialog of its own before the build parameters are asked: the overall
// bar of that dialog fills 0..kProbeShare, the import dialog starts from there.
inline constexpr int kProbeShare = 5;

struct FlowStage {
    std::atomic<int> done{0};
    std::atomic<int> total{0};
};
void runWithFlow(QWidget* parent, const QString& title, const QString& label,
                 const std::function<void()>& work, int showAfterMs = 150,
                 FlowStage* stage = nullptr, int overallSpan = 0);

// A string written by a worker thread and read by the UI thread: the current
// phase of an import.
class SharedText
{
public:
    void    set(const QString& s) { QMutexLocker l(&m_); t_ = s; }
    QString get() const           { QMutexLocker l(&m_); return t_; }
private:
    mutable QMutex m_;
    QString        t_;
};

// ── ImportProgress ───────────────────────────────────────────────────────────
//   What the Rust importer reports — a phase name now and then, and "n of m
//   points" inside the phases that can count — turned into the two bars: how
//   far the current phase is, and how far the whole import is.
//
//   Each phase has a weight (what share of the whole it usually takes); the
//   overall value is the weight of the phases finished plus the current one's
//   share of its own. Phases that a given import skips (no prescan for E57, no
//   split on disk, the in-memory builder instead of the streaming one) are
//   dropped from the total once a later phase shows they did not happen, and
//   the bar never moves backwards. The weights are a guess at typical costs,
//   not a measurement: they only have to make the bar move steadily.
//
//   onProgress / onPhase are called from the worker thread, update() from the
//   UI thread.
class ImportProgress
{
public:
    // `floorPercent`: how much of the whole operation is already behind (a
    // header-reading stage with its own dialog): the overall bar starts there.
    explicit ImportProgress(int floorPercent = 0) : floor_(floorPercent) {}
    void onPhase(const QString& rawPhase);
    void onProgress(long long done, long long total);
    // Pushes label and both bars to `dlg`.
    void update(FlowProgressDialog& dlg);

private:
    QMutex        m_;
    QString       label_, band_;
    long long     done_ = 0, total_ = 0;
    bool          inMemory_ = false;
    bool          append_   = false;    // adding data to an existing cloud
    QStringList   seen_;
    int           overallMax_ = 0;
    int           floor_      = 0;
};

// "pass 1: read + bin" → "Reading points and sorting them into the octree…"
// Importer phases are identifiers for logs; this is what the user is shown.
QString friendlyImportPhase(const QString& phase);
