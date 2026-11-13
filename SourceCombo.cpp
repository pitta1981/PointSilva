#include "SourceCombo.h"
#include "SourceState.h"
#include <QColorDialog>
#include <QCheckBox>
#include <QFontMetrics>
#include <QFrame>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QScreen>
#include <QSignalBlocker>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>

namespace {

QString swatchStyle(const QColor& c)
{
    return QString("QToolButton { background:%1; border:1px solid #555; border-radius:3px; }"
                   "QToolButton:hover { border:1px solid #fff; }").arg(c.name());
}

// A flat checkable button standing in for an "eye" / "padlock" check box.
QToolButton* toggleButton(const QString& on, const QString& off,
                          bool checked, const QString& tip)
{
    auto* b = new QToolButton;
    b->setCheckable(true);
    b->setChecked(checked);
    b->setAutoRaise(true);
    b->setToolTip(tip);
    b->setFixedSize(28, 24);
    auto sync = [b, on, off](bool c) { b->setText(c ? on : off); b->setStyleSheet(
        c ? "" : "QToolButton { color:#777; }"); };
    sync(checked);
    QObject::connect(b, &QToolButton::toggled, b, sync);
    return b;
}

} // namespace

SourceCombo::SourceCombo(QWidget* parent) : QComboBox(parent)
{
    addItem({});   // the single, permanent face of the closed box
    setSizeAdjustPolicy(QComboBox::AdjustToContents);
    setMinimumContentsLength(18);
    setToolTip("Merged sources: colour, visibility and lock of each scan.\n"
               "Hidden sources are not drawn and not selectable; locked sources "
               "cannot be modified.");
}

void SourceCombo::setState(SourceState* state)
{
    if (state_) disconnect(state_, nullptr, this, nullptr);
    state_ = state;
    if (state_) connect(state_, &SourceState::changed, this, &SourceCombo::refreshSummary);
    refreshSummary();
}

void SourceCombo::setColorByActive(bool on)
{
    colorByActive_ = on;
    if (panel_) {
        if (auto* cb = panel_->findChild<QCheckBox*>()) {
            const QSignalBlocker block(cb);
            cb->setChecked(on);
        }
    }
}

void SourceCombo::refreshSummary()
{
    if (!state_) { setItemText(0, "Sources"); return; }
    int locked = 0;
    for (const auto& e : state_->entries()) locked += e.locked ? 1 : 0;
    setItemText(0, QString("Sources: %1 / %2 on%3")
                       .arg(state_->visibleCount()).arg(state_->count())
                       .arg(locked ? QString("  🔒%1").arg(locked) : QString()));
}

void SourceCombo::buildPanel()
{
    dropPanel();
    panel_ = new QFrame(this, Qt::Popup);
    panel_->setFrameShape(QFrame::StyledPanel);

    auto* col = new QVBoxLayout(panel_);
    col->setContentsMargins(8, 6, 8, 6);
    col->setSpacing(4);

    // ── Colour by scan ───────────────────────────────────────────────────────
    auto* colorBy = new QCheckBox("Colour points by scan");
    colorBy->setChecked(colorByActive_);
    colorBy->setToolTip("Paint every point with the colour of the scan it comes from\n"
                        "(same as View → Color by → Source file).");
    connect(colorBy, &QCheckBox::toggled, this, [this](bool on) {
        colorByActive_ = on;
        emit colorByRequested(on);
    });
    col->addWidget(colorBy);

    // ── Header: bulk visibility ──────────────────────────────────────────────
    auto* head = new QHBoxLayout;
    auto* allOn  = new QPushButton("All on");
    auto* allOff = new QPushButton("All off");
    for (auto* b : { allOn, allOff }) { b->setFlat(true); b->setCursor(Qt::PointingHandCursor); }
    head->addWidget(new QLabel("<b>Sources</b>"));
    head->addStretch(1);
    head->addWidget(allOn);
    head->addWidget(allOff);
    col->addLayout(head);

    auto* line = new QFrame;
    line->setFrameShape(QFrame::HLine);
    line->setFrameShadow(QFrame::Sunken);
    col->addWidget(line);

    // ── One row per source ───────────────────────────────────────────────────
    auto* grid = new QGridLayout;
    grid->setHorizontalSpacing(8);
    grid->setVerticalSpacing(2);
    grid->addWidget(new QLabel("<small>id</small>"),   0, 0);
    grid->addWidget(new QLabel("<small>colour</small>"), 0, 1);
    grid->addWidget(new QLabel("<small>file</small>"), 0, 2);
    grid->addWidget(new QLabel("<small>show</small>"), 0, 3, Qt::AlignHCenter);
    grid->addWidget(new QLabel("<small>lock</small>"), 0, 4, Qt::AlignHCenter);

    const QFontMetrics fm(font());
    for (int i = 0; i < state_->count(); ++i) {
        const SourceState::Entry& e = state_->entry(i);
        const int row = i + 1;

        auto* id = new QLabel(QString::number(e.id));
        id->setMinimumWidth(fm.horizontalAdvance("00"));

        auto* sw = new QToolButton;
        sw->setFixedSize(34, 20);
        sw->setStyleSheet(swatchStyle(e.color));
        sw->setToolTip("Change colour");
        sw->setCursor(Qt::PointingHandCursor);

        auto* name = new QLabel(fm.elidedText(e.name, Qt::ElideMiddle, 260));
        name->setToolTip(e.name);

        auto* eye  = toggleButton("👁", "◌", e.visible, "Visible");
        auto* lock = toggleButton("🔒", "🔓", e.locked, "Locked: cannot be modified");

        grid->addWidget(id,   row, 0);
        grid->addWidget(sw,   row, 1);
        grid->addWidget(name, row, 2);
        grid->addWidget(eye,  row, 3, Qt::AlignHCenter);
        grid->addWidget(lock, row, 4, Qt::AlignHCenter);

        SourceState* st = state_;
        connect(eye,  &QToolButton::toggled, st, [st, i](bool on) { st->setVisible(i, on); });
        connect(lock, &QToolButton::toggled, st, [st, i](bool on) { st->setLocked(i, on); });
        connect(sw, &QToolButton::clicked, this, [this, i]() { pickColor(i); });
        // A colour changed from elsewhere keeps the swatch honest.
        connect(st, &SourceState::colorsChanged, sw, [st, sw, i]() {
            if (i < st->count()) sw->setStyleSheet(swatchStyle(st->entry(i).color));
        });
    }
    grid->setColumnStretch(2, 1);
    col->addLayout(grid);

    // Bulk buttons: refresh the eyes through the state's own signal.
    SourceState* st = state_;
    connect(allOn,  &QPushButton::clicked, st, [this, st]() { st->setAllVisible(true);  buildPanel(); showPopup(); });
    connect(allOff, &QPushButton::clicked, st, [this, st]() { st->setAllVisible(false); buildPanel(); showPopup(); });
}

void SourceCombo::showPopup()
{
    if (!state_ || state_->count() == 0) return;
    if (!panel_) buildPanel();
    if (panel_->isVisible()) return;

    panel_->adjustSize();
    QPoint pos = mapToGlobal(QPoint(0, height()));
    if (const QScreen* s = screen()) {
        const QRect avail = s->availableGeometry();
        pos.setX(std::min(pos.x(), avail.right()  - panel_->width()));
        if (pos.y() + panel_->height() > avail.bottom())
            pos.setY(mapToGlobal(QPoint(0, 0)).y() - panel_->height());
    }
    panel_->move(pos);
    panel_->show();
}

// Called from slots of the panel's own buttons: it must outlive them.
void SourceCombo::dropPanel()
{
    if (!panel_) return;
    panel_->hide();
    panel_->deleteLater();
    panel_ = nullptr;
}

void SourceCombo::hidePopup()
{
    if (panel_) panel_->hide();
    QComboBox::hidePopup();
}

void SourceCombo::pickColor(int row)
{
    if (!state_ || row < 0 || row >= state_->count()) return;
    hidePopup();
    dropPanel();   // rebuilt with the new colour when reopened

    // Non-native: a native colour panel is non-modal on macOS and would
    // return immediately.
    const QColor c = QColorDialog::getColor(
        state_->entry(row).color, window(),
        QString("Colour — %1").arg(state_->entry(row).name),
        QColorDialog::DontUseNativeDialog);
    if (c.isValid()) state_->setColor(row, c);
    QTimer::singleShot(0, this, [this]() { showPopup(); });
}
