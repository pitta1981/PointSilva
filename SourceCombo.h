#pragma once
#include <QComboBox>
#include <QPointer>

class SourceState;
class QFrame;

// ─────────────────────────────────────────────────────────────────────────────
//  SourceCombo — one row per merged source: id, colour, name, visibility, lock
// ─────────────────────────────────────────────────────────────────────────────
//
//   A QComboBox whose drop-down is a panel instead of a list. Clicking a
//   control inside it changes the SourceState and leaves the panel open, so
//   several sources can be switched in one go; a click outside closes it.
//   The closed box shows a summary ("Sources: 2 / 3 on").
//
//   The colour swatch opens a colour dialog (the panel closes meanwhile and
//   comes back afterwards).
class SourceCombo : public QComboBox {
    Q_OBJECT
public:
    explicit SourceCombo(QWidget* parent = nullptr);

    // nullptr clears it. The state is not owned.
    void setState(SourceState* state);

    // Whether the view is currently coloured by source; drives the check box
    // at the top of the panel. The combo only reports the user's wish
    // (colorByRequested): the owner switches the mode and calls this back.
    void setColorByActive(bool on);

    void showPopup() override;
    void hidePopup() override;

signals:
    void colorByRequested(bool on);

private:
    void refreshSummary();
    void buildPanel();
    void dropPanel();
    void pickColor(int row);

    QPointer<SourceState> state_;
    QPointer<QFrame>      panel_;
    bool                  colorByActive_ = false;
};
