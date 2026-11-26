#include "SourceExportDialog.h"
#include "PointMask.h"
#include "Registration.h"
#include <QApplication>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QFuture>
#include <QMessageBox>
#include <QProgressDialog>
#include <QtConcurrent/QtConcurrentRun>
#include <atomic>
#include <QButtonGroup>
#include <QCheckBox>
#include <QDialogButtonBox>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLocale>
#include <QPushButton>
#include <QRadioButton>
#include <QSpinBox>
#include <QPixmap>
#include <QIcon>
#include <QSet>
#include <QTableWidget>
#include <QVBoxLayout>

namespace {
enum Col { ColName = 0, ColFormat, ColPoints, ColAlign, ColFrame, ColCount };
enum LCol { LColName = 0, LColPoints, LColCode, LColCount };

// A table exactly as tall as its rows (up to maxRows, then it scrolls), so the
// layout reserves the room it really needs — on macOS rows are much taller
// than a fixed guess, and a short table let the widgets below overlap it.
void fitTable(QTableWidget* t, int maxRows)
{
    t->resizeRowsToContents();
    for (int r = 0; r < t->rowCount(); ++r)
        for (int c = 0; c < t->columnCount(); ++c)
            if (QWidget* w = t->cellWidget(r, c))
                t->setRowHeight(r, std::max(t->rowHeight(r), w->sizeHint().height() + 4));
    int h = t->horizontalHeader()->sizeHint().height() + 2 * t->frameWidth();
    for (int r = 0; r < std::min(t->rowCount(), maxRows); ++r) h += t->rowHeight(r);
    t->setFixedHeight(h);
    t->setVerticalScrollBarPolicy(t->rowCount() > maxRows ? Qt::ScrollBarAsNeeded : Qt::ScrollBarAlwaysOff);
    t->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
}
}

SourceExportDialog::SourceExportDialog(const OocCloud& cloud, const PointMask* mask, QWidget* parent)
    : QDialog(parent), cloud_(cloud), mask_(mask), ids_(SourceExport::sourceIds(cloud))
{
    setWindowTitle("Export sources");
    auto* root = new QVBoxLayout(this);
    root->setSpacing(10);

    // ── Sources ──────────────────────────────────────────────────────────────
    auto* srcBox = new QGroupBox("Sources", this);
    auto* sl = new QVBoxLayout(srcBox);
    table_ = new QTableWidget(static_cast<int>(ids_.size()), ColCount, srcBox);
    table_->setHorizontalHeaderLabels({"Source", "Format", "Points", "Alignment", "Export transformed"});
    table_->verticalHeader()->hide();
    table_->setSelectionMode(QAbstractItemView::NoSelection);
    table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table_->horizontalHeader()->setSectionResizeMode(ColName, QHeaderView::Stretch);
    for (int c = ColFormat; c < ColCount; ++c)
        table_->horizontalHeader()->setSectionResizeMode(c, QHeaderView::ResizeToContents);
    bool anyAligned = false;
    for (int r = 0; r < static_cast<int>(ids_.size()); ++r) {
        const int id = ids_[static_cast<size_t>(r)];
        const bool ok = SourceExport::exportable(cloud_, id);
        const SourceRegistration reg = SourceExport::registration(cloud_, id);
        anyAligned |= reg.aligned && ok;

        auto* name = new QTableWidgetItem(SourceExport::sourceName(cloud_, id));
        name->setFlags(ok ? (Qt::ItemIsUserCheckable | Qt::ItemIsEnabled) : Qt::NoItemFlags);
        name->setCheckState(Qt::Unchecked);
        if (!ok) name->setToolTip(SourceExport::describe(cloud_, id, SourceExportJob::Format::Las, false));
        table_->setItem(r, ColName, name);
        table_->setItem(r, ColFormat, new QTableWidgetItem(SourceExport::sourceFormatName(cloud_, id)));
        auto* pts = new QTableWidgetItem(QLocale().toString(static_cast<qulonglong>(SourceExport::sourcePoints(cloud_, id))));
        pts->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
        table_->setItem(r, ColPoints, pts);
        QString al = QString::fromUtf8("—");
        auto* alItem = new QTableWidgetItem;
        if (reg.aligned) {
            Rigid3d T;
            Rigid3d::fromMatrix(reg.matrix, T);
            al = QString("aligned: %1°, %2 m").arg(T.angleDeg(), 0, 'f', 2).arg(T.translationNorm(), 0, 'f', 2);
            alItem->setToolTip(QString("Original → cloud coordinates%1:\n%2%3")
                                   .arg(reg.at.isEmpty() ? QString() : QString(" (aligned %1)").arg(reg.at))
                                   .arg(QString::fromStdString(rigidToText(T)))
                                   .arg(reg.originalWktKnown
                                            ? (reg.originalWkt.isEmpty() ? QString("\nNo coordinate system declared before alignment.")
                                                                         : QString())
                                            : QString("\nThe coordinate system it had before alignment was not recorded.")));
        }
        alItem->setText(al);
        table_->setItem(r, ColAlign, alItem);

        // Aligned sources: export as the cloud stores them (transformed) or as they were.
        auto* fr = new QTableWidgetItem;
        if (reg.aligned && ok) {
            fr->setFlags(Qt::ItemIsUserCheckable | Qt::ItemIsEnabled);
            fr->setCheckState(Qt::Checked);
            fr->setToolTip("Ticked: the source as the cloud stores it, in the cloud's coordinates "
                           "(with its registration applied).\nUnticked: moved back by the inverse of "
                           "its registration, in the coordinates and coordinate system it had before alignment.");
        } else {
            fr->setFlags(Qt::NoItemFlags);
            fr->setText(QString::fromUtf8("—"));
        }
        table_->setItem(r, ColFrame, fr);
    }
    // Nothing aligned: the alignment columns and buttons would only say "—".
    table_->setColumnHidden(ColAlign, !anyAligned);
    table_->setColumnHidden(ColFrame, !anyAligned);
    fitTable(table_, 8);
    sl->addWidget(table_);
    auto* selRow = new QHBoxLayout;
    auto* allBtn = new QPushButton("All", srcBox);
    auto* noneBtn = new QPushButton("None", srcBox);
    auto* alBtn = new QPushButton("Aligned only", srcBox);
    auto* trBtn = new QPushButton("All transformed", srcBox);
    auto* orBtn = new QPushButton("All original", srcBox);
    alBtn->setVisible(anyAligned);
    trBtn->setVisible(anyAligned);
    orBtn->setVisible(anyAligned);
    trBtn->setToolTip("Tick \"Export transformed\" on every aligned source");
    orBtn->setToolTip("Untick it: aligned sources are exported as they were before alignment");
    selRow->addWidget(allBtn);
    selRow->addWidget(noneBtn);
    selRow->addWidget(alBtn);
    selRow->addSpacing(16);
    selRow->addWidget(trBtn);
    selRow->addWidget(orBtn);
    selRow->addStretch(1);
    sl->addLayout(selRow);
    root->addWidget(srcBox);
    connect(allBtn, &QPushButton::clicked, this, [this] { setAllChecked(1); });
    connect(noneBtn, &QPushButton::clicked, this, [this] { setAllChecked(0); });
    connect(alBtn, &QPushButton::clicked, this, [this] { setAllChecked(2); });
    connect(trBtn, &QPushButton::clicked, this, [this] { setAllFrames(true); });
    connect(orBtn, &QPushButton::clicked, this, [this] { setAllFrames(false); });

    // ── Format, output, coordinates ──────────────────────────────────────────
    auto* row = new QHBoxLayout;
    auto group = [&](const QString& title, std::initializer_list<QRadioButton**> buttons,
                     std::initializer_list<QString> labels) {
        auto* box = new QGroupBox(title, this);
        auto* l = new QVBoxLayout(box);
        auto* bg = new QButtonGroup(box);
        auto lab = labels.begin();
        for (QRadioButton** b : buttons) {
            *b = new QRadioButton(*lab++, box);
            bg->addButton(*b);
            l->addWidget(*b);
            connect(*b, &QRadioButton::toggled, this, [this] { refresh(); });
        }
        l->addStretch(1);
        row->addWidget(box);
    };
    group("Format", {&las_, &laz_, &e57_}, {"LAS", "LAZ (compressed LAS)", "E57"});
    group("Files", {&perSource_, &combined_}, {"One file per source", "All in one file"});
    root->addLayout(row);
    las_->setChecked(true);
    perSource_->setChecked(true);
#ifndef HAVE_COPC
    laz_->setEnabled(false);
    laz_->setToolTip("This build has no LAZ support (laz-perf)");
#endif
#ifndef HAVE_E57
    e57_->setEnabled(false);
    e57_->setToolTip("This build has no E57 support (libE57Format)");
#endif

    matrix_ = new QCheckBox("Save each aligned source's registration matrix next to its file (.txt)", this);
    matrix_->setChecked(true);
    matrix_->setToolTip("Four rows of four numbers, original → cloud coordinates: what was applied, "
                        "and what moves an export in original coordinates onto the cloud. "
                        "The alignment window loads it with Load matrix….");
    order_ = new QCheckBox("Restore the original point order where the stored index allows it", this);
    order_->setChecked(true);
    matrix_->setVisible(anyAligned);
    root->addWidget(matrix_);
    root->addWidget(order_);

    // ── Classifications and other information added after import ────────────
    if (mask_ && !mask_->isEmpty()) {
        std::vector<int> exportableIds;
        for (int id : ids_) if (SourceExport::exportable(cloud_, id)) exportableIds.push_back(id);
        QApplication::setOverrideCursor(Qt::WaitCursor);
        counts_ = SourceExport::maskCounts(cloud_, *mask_, exportableIds);
        QApplication::restoreOverrideCursor();
        uint64_t hiddenAll = 0;
        std::array<uint64_t, 64> labelAll{};
        for (const auto& kv : counts_.bySource) {
            hiddenAll += kv.second.hidden;
            for (int l = 0; l < 64; ++l) labelAll[static_cast<size_t>(l)] += kv.second.label[static_cast<size_t>(l)];
        }
        for (int l = 0; l < kMaxLabels; ++l)
            if (labelAll[static_cast<size_t>(l)]) labelIds_.push_back(l);

        if (!labelIds_.empty() || hiddenAll) {
            classBox_ = new QGroupBox("Classifications and hidden points (added in the viewer)", this);
            auto* cl = new QVBoxLayout(classBox_);
            if (!labelIds_.empty()) {
                classNote_ = new QLabel(classBox_);
                classNote_->setWordWrap(true);
                cl->addWidget(classNote_);
                labels_ = new QTableWidget(static_cast<int>(labelIds_.size()), LColCount, classBox_);
                labels_->setHorizontalHeaderLabels({"Classification", "Points", "LAS class code"});
                labels_->verticalHeader()->hide();
                labels_->setSelectionMode(QAbstractItemView::NoSelection);
                labels_->setEditTriggers(QAbstractItemView::NoEditTriggers);
                labels_->horizontalHeader()->setSectionResizeMode(LColName, QHeaderView::Stretch);
                labels_->horizontalHeader()->setSectionResizeMode(LColPoints, QHeaderView::ResizeToContents);
                labels_->horizontalHeader()->setSectionResizeMode(LColCode, QHeaderView::ResizeToContents);
                QSet<int> used;
                for (int row = 0; row < static_cast<int>(labelIds_.size()); ++row) {
                    const int l = labelIds_[static_cast<size_t>(row)];
                    const LabelDef& ld = mask_->label(l);
                    QString nm = QString::fromLatin1(ld.name);
                    if (nm.isEmpty()) nm = QString("Label %1").arg(l);
                    QPixmap pm(14, 14);
                    pm.fill(QColor(ld.r, ld.g, ld.b));
                    auto* it = new QTableWidgetItem(QIcon(pm), nm);
                    it->setFlags(Qt::ItemIsUserCheckable | Qt::ItemIsEnabled);
                    it->setCheckState(Qt::Checked);
                    labels_->setItem(row, LColName, it);
                    auto* pt = new QTableWidgetItem;
                    pt->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
                    labels_->setItem(row, LColPoints, pt);
                    int code = SourceExport::suggestedClass(nm);
                    if (code < 0 || used.contains(code)) {   // user-definable range: 64…
                        code = 64;
                        while (used.contains(code)) ++code;
                    }
                    used.insert(code);
                    auto* sp = new QSpinBox(labels_);
                    sp->setFrame(false);
                    sp->setAlignment(Qt::AlignRight);
                    sp->setRange(0, 255);
                    sp->setValue(code);
                    labels_->setCellWidget(row, LColCode, sp);
                    connect(sp, qOverload<int>(&QSpinBox::valueChanged), this, [this](int) { refresh(); });
                }
                labels_->horizontalHeader()->setSectionResizeMode(LColCode, QHeaderView::Fixed);
                labels_->setColumnWidth(LColCode, 130);
                fitTable(labels_, 6);
                cl->addWidget(labels_);
                auto* lr = new QHBoxLayout;
                auto* la = new QPushButton("All", classBox_);
                auto* ln = new QPushButton("None", classBox_);
                lr->addWidget(la); lr->addWidget(ln); lr->addStretch(1);
                cl->addSpacing(4);
                cl->addLayout(lr);
                connect(la, &QPushButton::clicked, this, [this] { setAllLabels(true); });
                connect(ln, &QPushButton::clicked, this, [this] { setAllLabels(false); });
                connect(labels_, &QTableWidget::itemChanged, this, [this](QTableWidgetItem*) { refresh(); });
            }
            if (hiddenAll) {
                hidden_ = new QCheckBox(classBox_);
                hidden_->setChecked(true);
                hidden_->setToolTip("Points hidden in the viewer (Hide). Unticked, they are left out of the "
                                    "files; the points of a LAS file are then written in octree order.");
                cl->addWidget(hidden_);
                connect(hidden_, &QCheckBox::toggled, this, [this] { refresh(); });
            }
            root->addSpacing(4);
            root->addWidget(classBox_);
        }
    }

    details_ = new QLabel(this);
    details_->setWordWrap(true);
    details_->setTextFormat(Qt::RichText);
    details_->setAlignment(Qt::AlignTop | Qt::AlignLeft);
    root->addSpacing(6);
    root->addWidget(details_);
    root->addStretch(1);

    buttons_ = new QDialogButtonBox(QDialogButtonBox::Cancel, this);
    buttons_->addButton("Export…", QDialogButtonBox::AcceptRole);
    connect(buttons_, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttons_, &QDialogButtonBox::rejected, this, &QDialog::reject);
    root->addWidget(buttons_);

    connect(table_, &QTableWidget::itemChanged, this, [this](QTableWidgetItem*) { refresh(); });
    setAllChecked(anyAligned ? 2 : 1);
    setMinimumWidth(720);
    adjustSize();   // as tall as the content, no taller
    fitHeight();
}

void SourceExportDialog::setAllFrames(bool transformed)
{
    QSignalBlocker block(table_);
    for (int r = 0; r < table_->rowCount(); ++r) {
        QTableWidgetItem* it = table_->item(r, ColFrame);
        if (it->flags() & Qt::ItemIsUserCheckable) it->setCheckState(transformed ? Qt::Checked : Qt::Unchecked);
    }
    refresh();
}

void SourceExportDialog::setAllLabels(bool on)
{
    if (!labels_) return;
    QSignalBlocker block(labels_);
    for (int r = 0; r < labels_->rowCount(); ++r)
        labels_->item(r, LColName)->setCheckState(on ? Qt::Checked : Qt::Unchecked);
    refresh();
}

void SourceExportDialog::setAllChecked(int mode)
{
    QSignalBlocker block(table_);
    for (int r = 0; r < table_->rowCount(); ++r) {
        QTableWidgetItem* it = table_->item(r, ColName);
        if (!(it->flags() & Qt::ItemIsUserCheckable)) continue;
        const bool on = mode == 1 || (mode == 2 && SourceExport::registration(cloud_, ids_[static_cast<size_t>(r)]).aligned);
        it->setCheckState(on ? Qt::Checked : Qt::Unchecked);
    }
    refresh();
}

std::vector<int> SourceExportDialog::checkedIds() const
{
    std::vector<int> v;
    for (int r = 0; r < table_->rowCount(); ++r)
        if (table_->item(r, ColName)->checkState() == Qt::Checked) v.push_back(ids_[static_cast<size_t>(r)]);
    return v;
}

SourceExportJob SourceExportDialog::job() const
{
    SourceExportJob j;
    j.sources = checkedIds();
    j.format = e57_->isChecked() ? SourceExportJob::Format::E57
             : laz_->isChecked() ? SourceExportJob::Format::Laz
                                 : SourceExportJob::Format::Las;
    j.combined = combined_->isChecked();
    for (int r = 0; r < table_->rowCount(); ++r) {
        const QTableWidgetItem* fr = table_->item(r, ColFrame);
        if (fr->flags() & Qt::ItemIsUserCheckable)
            j.frameOf[ids_[static_cast<size_t>(r)]] = fr->checkState() == Qt::Checked
                ? SourceExportJob::Frame::Aligned : SourceExportJob::Frame::Original;
    }
    if (mask_) {
        j.mask = mask_;
        j.includeHidden = !hidden_ || hidden_->isChecked();
        if (labels_ && j.format != SourceExportJob::Format::E57)
            for (int r = 0; r < labels_->rowCount(); ++r)
                if (labels_->item(r, LColName)->checkState() == Qt::Checked)
                    j.classOf[labelIds_[static_cast<size_t>(r)]] =
                        static_cast<QSpinBox*>(labels_->cellWidget(r, LColCode))->value();
    }
    j.writeMatrix = matrix_->isChecked();
    j.preserveOrder = order_->isChecked();
    return j;
}

void SourceExportDialog::refresh()
{
    if (!details_) return;
    const SourceExportJob j = job();
    bool anyAligned = false;
    for (int id : j.sources) anyAligned |= SourceExport::registration(cloud_, id).aligned;
    matrix_->setEnabled(anyAligned);
    combined_->setEnabled(j.sources.size() > 1 || combined_->isChecked());
    for (QAbstractButton* b : buttons_->buttons())
        if (buttons_->buttonRole(b) == QDialogButtonBox::AcceptRole) b->setEnabled(!j.sources.empty());

    bool blocked = false;
    QStringList lines;
    if (j.sources.empty()) lines << "Choose at least one source.";
    int shown = 0;
    QStringList crsSeen;
    for (int id : j.sources) {
        const SourceRegistration reg = SourceExport::registration(cloud_, id);
        const bool origFrame = reg.aligned && j.frameFor(id) == SourceExportJob::Frame::Original;
        if (shown++ < 8)
            lines << QString("<b>%1</b>: %2").arg(SourceExport::sourceName(cloud_, id).toHtmlEscaped(),
                                                   SourceExport::describe(cloud_, id, j.format, j.combined).toHtmlEscaped());
        if (origFrame && shown <= 8)
            lines << QString("&nbsp;&nbsp;moved back by the inverse of its registration%1, declaring the "
                             "coordinate system it had before")
                         .arg(SourceExport::sourceFormatName(cloud_, id) == "LAS" && j.format != SourceExportJob::Format::E57 && !j.combined
                                  ? " (X/Y/Z requantised at the file's own scale, every other byte kept)"
                                  : SourceExport::sourceFormatName(cloud_, id) == "E57" && j.format == SourceExportJob::Format::E57 && !j.combined
                                        ? " (scan and image poses moved, records untouched)" : "");
        if (origFrame && !reg.originalWktKnown)
            lines << QString("&nbsp;&nbsp;⚠ %1: the coordinate system it had before alignment was not recorded "
                             "(aligned with an earlier version) — the file will declare none.")
                         .arg(SourceExport::sourceName(cloud_, id).toHtmlEscaped());
        crsSeen << (origFrame ? reg.originalWkt : QString("cloud"));
    }
    if (shown > 8) lines << QString("… and %1 more").arg(shown - 8);
    crsSeen.removeDuplicates();
    if (j.combined && crsSeen.size() > 1)
        lines << "⚠ In original coordinates the chosen sources are in different systems; one file "
                 "will mix them and declare no coordinate system.";
    if (j.combined && j.format != SourceExportJob::Format::E57)
        lines << "One LAS file: LAS 1.4 point format 6 (7 with colour); each point keeps its "
                 "source's point source id, or its scan index for E57 sources.";
    if (j.combined && j.format == SourceExportJob::Format::E57)
        lines << "One E57 file: each E57 source contributes its scans and images, each LAS source one scan.";

    // ── What was added after import ──────────────────────────────────────────
    if (classBox_) {
        MaskCounts::Per sum;
        for (int id : j.sources) {
            const auto it = counts_.bySource.find(id);
            if (it == counts_.bySource.end()) continue;
            sum.hidden += it->second.hidden;
            for (size_t l = 0; l < 64; ++l) sum.label[l] += it->second.label[l];
        }
        const bool toE57 = j.format == SourceExportJob::Format::E57;
        if (labels_) {
            labels_->setEnabled(!toE57);
            for (int r = 0; r < labels_->rowCount(); ++r)
                labels_->item(r, LColPoints)->setText(
                    QLocale().toString(static_cast<qulonglong>(sum.label[static_cast<size_t>(labelIds_[static_cast<size_t>(r)])])));
            classNote_->setText(toE57
                ? "E57 has no classification field: classifications are written only to LAS or LAZ."
                : "Ticked classifications are written as the LAS class code on the right (ASPRS: 2 ground, "
                  "6 building; 64+ user-defined); other points keep their original class. A legend "
                  "(_classes.txt) goes next to the file.");
        }
        if (hidden_)
            hidden_->setText(QString("Include points hidden in the viewer (%1 in the chosen sources)")
                                 .arg(QLocale().toString(static_cast<qulonglong>(sum.hidden))));
        if (!toE57 && !j.classOf.empty()) {
            QSet<int> codes;
            for (const auto& kv : j.classOf) codes.insert(kv.second);
            if (codes.size() < static_cast<int>(j.classOf.size()))
                lines << "Some classifications share a LAS class code: they are written as the same class.";
            if (!j.combined)
                for (int id : j.sources) {
                    const int fmt = SourceExport::lasFormat(cloud_, id);
                    if (fmt < 0 || fmt > 5) continue;
                    for (const auto& kv : j.classOf)
                        if (kv.second > 31) {
                            lines << QString("⚠ %1 is LAS point format %2: its class holds 0–31, but a code of %3 "
                                             "is chosen. Lower it, or export all in one file (LAS 1.4).")
                                         .arg(SourceExport::sourceName(cloud_, id).toHtmlEscaped()).arg(fmt).arg(kv.second);
                            blocked = true;
                            break;
                        }
                }
        }
        if (hidden_ && !j.includeHidden && !toE57 && !j.combined && j.sources.size() > 0 && j.preserveOrder)
            lines << "Hidden points are left out: LAS files are written in octree order, not the original one.";
    }
    for (QAbstractButton* b : buttons_->buttons())
        if (buttons_->buttonRole(b) == QDialogButtonBox::AcceptRole) b->setEnabled(!j.sources.empty() && !blocked);
    details_->setText(lines.join("<br>"));
    fitHeight();
}

// A top-level window does not account for the wrapped labels' height when it
// sizes itself, so the layout got squeezed and buttons overlapped the tables.
// Grow to what the layout needs at the current width, and never allow less.
void SourceExportDialog::fitHeight()
{
    if (!layout() || !buttons_) return;
    const int need = layout()->totalHeightForWidth(width());
    if (need <= 0) return;
    setMinimumHeight(need);
    if (height() < need) resize(width(), need);
}

// ── The whole interactive export: dialog, destination, run, report ───────────
bool SourceExportDialog::execAndRun(const OocCloud& cloud, QWidget* parent, QString* status,
                                    const PointMask* mask)
{
    SourceExportDialog dlg(cloud, mask, parent);
    if (dlg.exec() != QDialog::Accepted) return false;
    SourceExportJob job = dlg.job();
    if (job.sources.empty()) return false;

    // ── Destination ──────────────────────────────────────────────────────────
    const QString dir0 = QFileInfo(cloud.sourcePath()).path();
    QString ext = job.format == SourceExportJob::Format::E57 ? "e57"
                : job.format == SourceExportJob::Format::Laz ? "laz" : "las";
    if (job.combined || job.sources.size() == 1) {
        const QString name = job.combined
            ? QFileInfo(cloud.sourcePath()).completeBaseName() + "_sources." + ext
            : SourceExport::fileName(cloud, job.sources.front(), job);
        QString out = QFileDialog::getSaveFileName(parent, "Export to", dir0 + "/" + name,
                                                   QString("%1 (*.%2)").arg(ext.toUpper(), ext));
        if (out.isEmpty()) return false;
        if (QFileInfo(out).suffix().toLower() != ext) out += "." + ext;
        job.outPath = out;
        job.outIsFile = !job.combined;   // one source: its file goes exactly where asked
    } else {
        const QString folder = QFileDialog::getExistingDirectory(parent, "Export the sources into", dir0);
        if (folder.isEmpty()) return false;
        job.outPath = folder;
        QStringList clash;
        for (int id : job.sources)
            if (QFileInfo::exists(QDir(folder).filePath(SourceExport::fileName(cloud, id, job))))
                clash << SourceExport::fileName(cloud, id, job);
        if (!clash.isEmpty() &&
            QMessageBox::question(parent, "Export sources",
                QString("These files exist and will be replaced:\n%1").arg(clash.join("\n")))
                != QMessageBox::Yes)
            return false;
    }

    // ── Run ──────────────────────────────────────────────────────────────────
    QProgressDialog prog("Exporting…", QString(), 0, 100, parent);
    prog.setWindowModality(Qt::WindowModal);
    prog.setMinimumDuration(0);
    prog.setCancelButton(nullptr);
    prog.setValue(0);
    QApplication::processEvents();
    std::atomic<int> pct{0};
    job.progress = [&pct](int p) { pct.store(p, std::memory_order_relaxed); };
    QStringList written;
    QString err;
    bool ok = false;
    QFuture<void> fut = QtConcurrent::run([&] { ok = SourceExport::run(cloud, job, &written, &err); });
    while (fut.isRunning()) {
        QApplication::processEvents(QEventLoop::AllEvents, 30);
        prog.setValue(pct.load(std::memory_order_relaxed));
    }
    fut.waitForFinished();
    prog.close();
    if (!ok) {
        QMessageBox::critical(parent, "Export failed", err.isEmpty() ? "Unknown error" : err);
        return false;
    }
    qint64 bytes = 0;
    QStringList names;
    for (const QString& f : written) { bytes += QFileInfo(f).size(); names << QFileInfo(f).fileName(); }
    if (status) *status = QString("  💾 Exported %1 file(s), %2 MB").arg(written.size()).arg(bytes / 1048576.0, 0, 'f', 1);
    QMessageBox::information(parent, "Export complete",
        QString("Wrote into %1:\n%2").arg(QFileInfo(written.value(0)).absolutePath(), names.join("\n")));
    return true;
}
