#pragma once
#include <QDialog>

// ── Help → About PointSilva Studio ───────────────────────────────────────────
//   The splash picture (SplashArt) with the complete version line, which can be
//   selected and copied into a bug report, and the way to the licence and
//   third-party dialogs (LegalDialogs.h).
class AboutDialog : public QDialog
{
    Q_OBJECT
public:
    explicit AboutDialog(QWidget* parent = nullptr);
};
