#include "FlowProgressDialog.h"
#include <QApplication>
#include <QEventLoop>
#include <QFutureWatcher>
#include <QHBoxLayout>
#include <QLabel>
#include <QLinearGradient>
#include <QPainter>
#include <QMutexLocker>
#include <QProgressBar>
#include <QPushButton>
#include <QRadialGradient>
#include <QVBoxLayout>
#include <QtConcurrent/QtConcurrent>
#include <algorithm>
#include <cmath>
#include <memory>

namespace {

constexpr int   kLeaves      = 8;                 // binary tree, 8 leaves → 15 nodes
constexpr int   kFirstLeaf   = kLeaves - 1;
constexpr int   kPoints      = 46;
constexpr int   kMaxParticles = 140;
constexpr float kSpawnPerSec = 24.f;
constexpr int   kTrail       = 7;

const QColor kYellow(255, 214, 10);
const QColor kGreen (92, 224, 98);

QColor mix(const QColor& a, const QColor& b, float t)
{
    t = std::clamp(t, 0.f, 1.f);
    return QColor(int(a.red()   + (b.red()   - a.red())   * t),
                  int(a.green() + (b.green() - a.green()) * t),
                  int(a.blue()  + (b.blue()  - a.blue())  * t));
}

} // namespace

// ─────────────────────────────────────────────────────────────────────────────
//  FlowAnimationWidget
// ─────────────────────────────────────────────────────────────────────────────

FlowAnimationWidget::FlowAnimationWidget(QWidget* parent) : QWidget(parent)
{
    setAttribute(Qt::WA_OpaquePaintEvent, false);
    timer_.setInterval(16);
    QObject::connect(&timer_, &QTimer::timeout, this, [this] {
        const qint64 now = clock_.nsecsElapsed();
        // A UI stall must not make the particles teleport on the next frame.
        const float dt = std::min(0.05f, float(double(now - lastNs_) * 1e-9));
        lastNs_ = now;
        advance(dt);
        update();
    });
    layout();
}

void FlowAnimationWidget::showEvent(QShowEvent*)
{
    clock_.start();
    lastNs_ = 0;
    timer_.start();
}

void FlowAnimationWidget::hideEvent(QHideEvent*) { timer_.stop(); }

void FlowAnimationWidget::layout()
{
    area_ = QRectF(rect()).adjusted(14, 12, -14, -12);
    if (area_.width() < 10 || area_.height() < 10) return;

    const double L = area_.left(), W = area_.width(), T = area_.top(), H = area_.height();
    // Heap-ordered binary tree: node n has children 2n+1, 2n+2; leaves 7..14.
    const double levelX[4] = { L + 0.95 * W, L + 0.82 * W, L + 0.68 * W, L + 0.53 * W };
    nodes_.assign(2 * kLeaves - 1, Node{});
    for (int k = 0; k < kLeaves; ++k) {
        Node& n = nodes_[kFirstLeaf + k];
        n.level  = 3;
        n.pos    = { levelX[3], T + (k + 0.5) / kLeaves * H };
    }
    for (int i = kFirstLeaf - 1; i >= 0; --i) {
        Node& n = nodes_[i];
        n.pos    = { 0, (nodes_[2 * i + 1].pos.y() + nodes_[2 * i + 2].pos.y()) * 0.5 };
        n.level  = (i == 0) ? 0 : (i < 3 ? 1 : 2);
        n.pos.setX(levelX[n.level]);
    }
    for (int i = 1; i < nodes_.size(); ++i) nodes_[i].parent = (i - 1) / 2;

    // The "point cloud": a loose cluster on the left, fixed positions.
    std::mt19937 g(777);
    std::uniform_real_distribution<double> u(0.0, 1.0);
    points_.resize(kPoints);
    for (Point& p : points_) {
        // Denser toward the middle of the cluster, like a scan.
        const double fx = 0.5 * (u(g) + u(g));
        p.pos   = { L + fx * 0.30 * W, T + u(g) * H };
        p.leaf  = std::clamp(int((p.pos.y() - T) / H * kLeaves), 0, kLeaves - 1);
        p.phase = float(u(g) * 6.2831853);
    }
    particles_.clear();
}

QPointF FlowAnimationWidget::bezier(const Particle& p, float u) const
{
    const float v = 1.f - u;
    return p.a * (v * v * v) + p.c1 * (3 * v * v * u) + p.c2 * (3 * v * u * u) + p.b * (u * u * u);
}

void FlowAnimationWidget::spawn()
{
    if (points_.isEmpty() || particles_.size() >= kMaxParticles) return;
    std::uniform_real_distribution<float> u(0.f, 1.f);
    const Point& src = points_[std::uniform_int_distribution<int>(0, points_.size() - 1)(rng_)];
    // Mostly the leaf its point belongs to, sometimes the neighbour: the octree
    // cell a point lands in is not a clean function of its screen position.
    int leaf = src.leaf;
    if (u(rng_) < 0.18f) leaf = std::clamp(leaf + (u(rng_) < 0.5f ? -1 : 1), 0, kLeaves - 1);

    Particle p;
    p.a    = src.pos;
    p.b    = nodes_[kFirstLeaf + leaf].pos;
    const double dx = p.b.x() - p.a.x();
    const double wob = (u(rng_) - 0.5) * 0.5 * area_.height();
    p.c1   = { p.a.x() + dx * 0.45, p.a.y() + wob };
    p.c2   = { p.b.x() - dx * 0.35, p.b.y() - wob * 0.4 };
    p.speed = 1.f / (0.75f + 0.5f * u(rng_));
    p.dest  = kFirstLeaf + leaf;
    particles_.push_back(p);
}

void FlowAnimationWidget::advance(float dt)
{
    time_ += dt;
    for (Node& n : nodes_) n.pulse = std::max(0.f, n.pulse - dt * 1.5f);

    spawnDebt_ += double(kSpawnPerSec) * dt;
    while (spawnDebt_ >= 1.0) { spawn(); spawnDebt_ -= 1.0; }

    std::uniform_real_distribution<float> u(0.f, 1.f);
    for (int i = 0; i < particles_.size();) {
        Particle& p = particles_[i];
        p.u += p.speed * dt;
        p.trail.push_back(bezier(p, std::min(p.u, 1.f)));
        if (p.trail.size() > kTrail) p.trail.removeFirst();

        if (p.u < 1.f) { ++i; continue; }

        // Arrived: the node lights up; then on up the tree, or the end.
        nodes_[p.dest].pulse = 1.f;
        ++p.hops;
        const int parent = nodes_[p.dest].parent;
        const float carry = (p.hops == 1) ? 0.6f : 0.88f;
        if (parent < 0 || u(rng_) > carry) { particles_.removeAt(i); continue; }

        p.a  = nodes_[p.dest].pos;
        p.b  = nodes_[parent].pos;
        p.c1 = p.a + (p.b - p.a) / 3.0;
        p.c2 = p.a + (p.b - p.a) * (2.0 / 3.0);
        p.u  = 0.f;
        p.speed = 1.f / 0.42f;
        p.dest  = parent;
        ++i;
    }
}

void FlowAnimationWidget::paintEvent(QPaintEvent*)
{
    if (nodes_.isEmpty() || area_ != QRectF(rect()).adjusted(14, 12, -14, -12)) layout();
    if (nodes_.isEmpty()) return;

    QPainter g(this);
    g.setRenderHint(QPainter::Antialiasing);

    // A dark card whatever the system theme: yellow and green glow on it, and
    // are muddy on white.
    QLinearGradient bg(0, 0, 0, height());
    bg.setColorAt(0, QColor(22, 28, 20));
    bg.setColorAt(1, QColor(12, 16, 12));
    g.setPen(Qt::NoPen);
    g.setBrush(bg);
    g.drawRoundedRect(QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5), 10, 10);

    // Tree edges, brighter where energy just passed.
    for (int i = 1; i < nodes_.size(); ++i) {
        const Node& n = nodes_[i];
        const float act = std::max(n.pulse, nodes_[n.parent].pulse);
        g.setPen(QPen(QColor(110, 210, 110, int(40 + 110 * act)), 1.2 + 0.8 * act));
        g.drawLine(n.pos, nodes_[n.parent].pos);
    }

    // The points: yellow, twinkling.
    g.setPen(Qt::NoPen);
    for (const Point& p : points_) {
        const float tw = 0.55f + 0.35f * std::sin(float(time_) * 2.2f + p.phase);
        QColor c = kYellow;
        c.setAlphaF(std::clamp(tw, 0.f, 1.f));
        g.setBrush(c);
        g.drawEllipse(p.pos, 2.2, 2.2);
    }

    // Particles: a short fading trail and a glowing head, yellow → green by
    // how far along the way from the cloud to the root they are.
    const double x0 = area_.left() + 0.12 * area_.width();
    const double span = 0.83 * area_.width();
    for (const Particle& p : particles_) {
        const int n = p.trail.size();
        for (int k = 0; k < n; ++k) {
            const float f = float(k + 1) / float(n);           // 0 old … 1 head
            const float t = float((p.trail[k].x() - x0) / span);
            QColor c = mix(kYellow, kGreen, t);
            c.setAlphaF(0.55f * f * f);
            g.setBrush(c);
            const double r = 0.8 + 1.6 * f;
            g.drawEllipse(p.trail[k], r, r);
        }
        if (n == 0) continue;
        const QPointF head = p.trail.last();
        const QColor hc = mix(kYellow, kGreen, float((head.x() - x0) / span));
        QRadialGradient glow(head, 7.5);
        QColor c0 = hc; c0.setAlphaF(0.55f);
        QColor c1 = hc; c1.setAlphaF(0.0f);
        glow.setColorAt(0, c0);
        glow.setColorAt(1, c1);
        g.setBrush(glow);
        g.drawEllipse(head, 7.5, 7.5);
        g.setBrush(mix(hc, Qt::white, 0.55f));
        g.drawEllipse(head, 2.1, 2.1);
    }

    // The nodes: dark green at rest, bright green and haloed when charged.
    static const double radius[4] = { 7.5, 6.2, 5.2, 4.4 };
    for (const Node& n : nodes_) {
        const double r = radius[n.level];
        if (n.pulse > 0.01f) {
            QRadialGradient halo(n.pos, r * (2.4 + 1.4 * n.pulse));
            QColor h0 = kGreen; h0.setAlphaF(0.55f * n.pulse);
            QColor h1 = kGreen; h1.setAlphaF(0.f);
            halo.setColorAt(0, h0);
            halo.setColorAt(1, h1);
            g.setPen(Qt::NoPen);
            g.setBrush(halo);
            g.drawEllipse(n.pos, r * (2.4 + 1.4 * n.pulse), r * (2.4 + 1.4 * n.pulse));
        }
        g.setPen(QPen(mix(QColor(70, 150, 78), kGreen, n.pulse), 1.4));
        g.setBrush(mix(QColor(24, 52, 30), QColor(120, 245, 120), n.pulse));
        g.drawEllipse(n.pos, r, r);
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  FlowProgressDialog
// ─────────────────────────────────────────────────────────────────────────────

FlowProgressDialog::FlowProgressDialog(const QString& title, QWidget* parent)
    : QDialog(parent, Qt::Dialog | Qt::CustomizeWindowHint | Qt::WindowTitleHint
                      | Qt::WindowCloseButtonHint)
{
    setWindowTitle(title);
    setMinimumWidth(480);

    anim_   = new FlowAnimationWidget(this);
    label_  = new QLabel(this);
    label_->setWordWrap(true);
    bar_    = new QProgressBar(this);
    bar_->setRange(0, 100);
    bar_->setValue(0);
    overallLabel_ = new QLabel("Overall", this);
    overallBar_   = new QProgressBar(this);
    overallBar_->setRange(0, 100);
    overallBar_->setValue(0);
    overallLabel_->hide();
    overallBar_->hide();
    cancel_ = new QPushButton("Cancel", this);
    QObject::connect(cancel_, &QPushButton::clicked, this, [this] { reject(); });

    auto* row = new QHBoxLayout;
    row->addWidget(bar_, 1);
    row->addWidget(cancel_);

    auto* lay = new QVBoxLayout(this);
    lay->addWidget(anim_, 1);
    lay->addWidget(label_);
    lay->addLayout(row);
    lay->addWidget(overallLabel_);
    lay->addWidget(overallBar_);
}

void FlowProgressDialog::setOverall(int percent)
{
    if (overallBar_->isHidden()) { overallLabel_->show(); overallBar_->show(); }
    overallBar_->setValue(std::clamp(percent, 0, 100));
}

void FlowProgressDialog::setLabelText(const QString& text)
{
    if (!canceled_) label_->setText(text);
}

void FlowProgressDialog::setValue(int percent)
{
    if (canceled_) return;
    if (percent < 0) {
        if (!busy_) { bar_->setRange(0, 0); busy_ = true; }   // moving, no percentage
        return;
    }
    if (busy_) { bar_->setRange(0, 100); busy_ = false; }
    bar_->setValue(std::min(percent, 100));
}

void FlowProgressDialog::setProgress(long long done, long long total)
{
    if (done > 0 && total > 1 && done < total)
        setValue(int(std::min<long long>(99, done * 100 / total)));
    else
        setValue(-1);
}

void FlowProgressDialog::setCancelEnabled(bool on) { cancel_->setVisible(on); }

// Cancelling an import takes as long as the worker needs to notice. The dialog
// therefore stays up, says so, and keeps animating until its owner is done
// with it — hiding it would bring back exactly the "is it dead?" gap.
void FlowProgressDialog::reject()
{
    if (canceled_) return;
    canceled_ = true;
    cancel_->setEnabled(false);
    label_->setText("Cancelling…");
    if (busy_) { bar_->setRange(0, 0); }
}

void FlowProgressDialog::showEvent(QShowEvent* e)
{
    QDialog::showEvent(e);
    raise();
    activateWindow();
}

// ─────────────────────────────────────────────────────────────────────────────
//  runWithFlow
// ─────────────────────────────────────────────────────────────────────────────

void runWithFlow(QWidget* parent, const QString& title, const QString& label,
                 const std::function<void()>& work, int showAfterMs,
                 FlowStage* stage, int overallSpan)
{
    QEventLoop loop;
    QFutureWatcher<void> watcher;
    std::unique_ptr<FlowProgressDialog> dlg;
    bool finished = false;

    QObject::connect(&watcher, &QFutureWatcher<void>::finished, &loop, [&] {
        finished = true;
        loop.quit();
    });
    QTimer::singleShot(showAfterMs, &loop, [&] {
        if (finished) return;
        dlg = std::make_unique<FlowProgressDialog>(title, parent);
        dlg->setCancelEnabled(false);
        dlg->setLabelText(label);
        dlg->setValue(-1);
        if (overallSpan > 0) dlg->setOverall(0);
        dlg->setWindowModality(parent ? Qt::WindowModal : Qt::ApplicationModal);
        dlg->show();
    });
    QTimer follow;
    if (stage) {
        QObject::connect(&follow, &QTimer::timeout, &loop, [&] {
            if (!dlg) return;
            const int t = stage->total.load(), d = stage->done.load();
            dlg->setValue(t > 0 ? std::min(100, d * 100 / t) : -1);
            if (overallSpan > 0) dlg->setOverall(t > 0 ? overallSpan * d / t : 0);
        });
        follow.start(40);
    }

    watcher.setFuture(QtConcurrent::run(work));
    // No user input while it runs: nothing here can be cancelled, and a click
    // on the window behind would re-enter the very action that is running.
    loop.exec(QEventLoop::ExcludeUserInputEvents);
}

// ─────────────────────────────────────────────────────────────────────────────
//  Phase names
// ─────────────────────────────────────────────────────────────────────────────

QString friendlyImportPhase(const QString& phase)
{
    if (phase.startsWith("read source ")) {
        const QString which = phase.mid(12);      // "3", or "1–8" while several are read at once
        return (which.contains(QChar(0x2013)) ? "Reading sources " : "Reading source ") + which + "…";
    }
    if (phase == "probe source" || phase == "probe sources") return "Reading file headers…";
    if (phase == "peek bbox")             return "Reading the bounding box…";
    if (phase == "bbox pass" || phase == "bbox") return "Measuring the bounding box…";
    if (phase == "prescan")               return "Scanning point positions to plan the octree…";
    if (phase == "setup + plan")          return "Planning the octree…";
    if (phase == "read")                  return "Reading points…";
    if (phase == "pass 1: read + bin")    return "Reading points and sorting them into the octree…";
    if (phase == "pass 2: split on disk") return "Splitting oversized cells…";
    if (phase == "pass 2: build pieces")  return "Building the octree…";
    if (phase == "skeleton")              return "Assembling the upper levels…";
    if (phase == "octree build")          return "Building the octree…";
    if (phase == "output setup")          return "Preparing the output file…";
    if (phase == "finalize" || phase == "source list") return "Writing the file index…";
    // Adding data to an existing cloud (rust/ooc_import/src/append.rs)
    if (phase == "open target")           return "Reading the cloud's index…";
    if (phase == "read new data")         return "Reading the points to add…";
    if (phase == "clone target")          return "Preparing a working copy of the cloud…";
    if (phase == "insert into the tree")  return "Inserting the points into the octree…";
    if (phase == "write changed nodes")   return "Writing the changed nodes…";
    if (phase == "convert attributes")    return "Converting the cloud to multi-source…";
    return phase.isEmpty() ? QString() : phase.left(1).toUpper() + phase.mid(1) + "…";
}

// ─────────────────────────────────────────────────────────────────────────────
//  ImportProgress
// ─────────────────────────────────────────────────────────────────────────────

namespace {

struct Band { const char* name; int weight; bool counts; };

// Phase names as the importer reports them (see rust/ooc_import), in order.
const Band kStreamingChain[] = {
    {"probe source", 1, false},        {"probe sources", 1, false},
    {"peek bbox", 1, false},           {"bbox pass", 6, true},
    {"prescan", 10, true},             {"pass 1: read + bin", 40, true},
    {"pass 2: split on disk", 4, false}, {"setup + plan", 2, false},
    {"pass 2: build pieces", 30, true}, {"skeleton", 2, false},
    {"finalize", 3, false},            {"source list", 1, false},
};
const Band kMemoryChain[] = {
    {"probe source", 1, false},        {"probe sources", 1, false},
    {"peek bbox", 1, false},           {"bbox pass", 6, true},
    {"read", 40, true},                {"bbox", 1, false},
    {"output setup", 1, false},        {"octree build", 40, true},
    {"finalize", 4, false},            {"source list", 1, false},
};

const Band kAppendChain[] = {
    {"open target", 1, false},         {"probe sources", 1, false},
    {"read new data", 40, true},       {"clone target", 2, false},
    {"insert into the tree", 15, false}, {"write changed nodes", 20, true},
    {"convert attributes", 15, true},  {"finalize", 3, false},
};

}  // namespace

void ImportProgress::onPhase(const QString& raw)
{
    QMutexLocker l(&m_);
    label_ = friendlyImportPhase(raw);
    // A merge announces which source it is reading in the middle of the one
    // reading phase: that changes the label, not where the bars are.
    if (raw.startsWith("read source ")) return;
    if (raw == "read" || raw == "bbox" || raw == "output setup" || raw == "octree build")
        inMemory_ = true;
    if (raw == "open target") append_ = true;
    band_  = raw;
    done_  = 0;
    total_ = 0;
    if (!seen_.contains(raw)) seen_ << raw;
}

void ImportProgress::onProgress(long long done, long long total)
{
    QMutexLocker l(&m_);
    done_  = done;
    total_ = total;
}

void ImportProgress::update(FlowProgressDialog& dlg)
{
    QString label;
    int phasePct = -1, overall = -1;
    {
        QMutexLocker l(&m_);
        label = label_;
        const Band* chain = append_ ? kAppendChain : inMemory_ ? kMemoryChain : kStreamingChain;
        const int   n     = append_   ? int(std::size(kAppendChain))
                          : inMemory_ ? int(std::size(kMemoryChain)) : int(std::size(kStreamingChain));
        int idx = -1;
        for (int i = 0; i < n; ++i)
            if (band_ == QLatin1String(chain[i].name)) { idx = i; break; }
        if (idx >= 0) {
            const Band& b = chain[idx];
            double frac = 0.0;
            if (b.counts && total_ > 1) {
                frac = std::clamp(double(done_) / double(total_), 0.0, 1.0);
                phasePct = int(frac * 100.0);
            }
            double total = 0, finished = 0;
            for (int i = 0; i < n; ++i) {
                if (i < idx && !seen_.contains(QLatin1String(chain[i].name))) continue;   // did not happen
                total += chain[i].weight;
                if (i < idx)       finished += chain[i].weight;
                else if (i == idx) finished += chain[i].weight * frac;
            }
            overallMax_ = std::max(overallMax_, std::min(99, int(finished * 100.0 / total)));
        }
        overall = floor_ + overallMax_ * (100 - floor_) / 100;
    }
    if (!label.isEmpty()) dlg.setLabelText(label);
    dlg.setValue(phasePct);       // -1: this phase has nothing to count — moving bar
    dlg.setOverall(overall);
}
