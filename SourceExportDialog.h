#pragma once
#include "SourceExport.h"
#include <QDialog>

class OocCloud;
class PointMask;
class QSpinBox;
class QTableWidget;
class QRadioButton;
class QCheckBox;
class QGroupBox;
class QLabel;
class QPushButton;
class QDialogButtonBox;

// ── SourceExportDialog ───────────────────────────────────────────────────────
//   Chooses what File → Export sources… writes: which sources (a table with
//   format, points and alignment — and, for an aligned one, a tick for
//   exporting it transformed or as it was before alignment), the format (LAS,
//   LAZ, E57), one file per source or one for all, whether the registration
//   matrices go along, and what was added to the cloud after import: which
//   of its classifications (labels) are written, as which LAS class code, and
//   whether hidden points are exported. What each choice keeps or drops is
//   described live.
//   The destination is asked afterwards (MainWindow::onExportSources).
class SourceExportDialog : public QDialog
{
    Q_OBJECT
public:
    explicit SourceExportDialog(const OocCloud& cloud, const PointMask* mask = nullptr, QWidget* parent = nullptr);

    // The job as chosen, without outPath.
    SourceExportJob job() const;

    // File → Export sources…: the dialog, then the destination (a folder, or a
    // file for one source or a combined export), the run with a progress
    // dialog, and the report. False if cancelled or failed (reported);
    // `status` gets a one-line summary.
    static bool execAndRun(const OocCloud& cloud, QWidget* parent, QString* status = nullptr,
                           const PointMask* mask = nullptr);

private:
    void refresh();
    void setAllChecked(int mode);   // 0 none, 1 all, 2 aligned only
    void setAllFrames(bool transformed);
    void setAllLabels(bool on);
    void fitHeight();
    std::vector<int> checkedIds() const;

    const OocCloud&   cloud_;
    const PointMask*  mask_ = nullptr;
    std::vector<int>  ids_;
    QTableWidget*     table_ = nullptr;
    QRadioButton*     las_ = nullptr;
    QRadioButton*     laz_ = nullptr;
    QRadioButton*     e57_ = nullptr;
    QRadioButton*     perSource_ = nullptr;
    QRadioButton*     combined_ = nullptr;
    QCheckBox*        matrix_ = nullptr;
    QCheckBox*        order_ = nullptr;
    QGroupBox*        classBox_ = nullptr;
    QTableWidget*     labels_ = nullptr;
    QCheckBox*        hidden_ = nullptr;
    QLabel*           classNote_ = nullptr;
    std::vector<int>  labelIds_;                // mask label id of each row of labels_
    MaskCounts        counts_;
    QLabel*           details_ = nullptr;
    QDialogButtonBox* buttons_ = nullptr;
};
