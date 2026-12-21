#pragma once
#include <QDialog>

// ── Dialogs opened from the About window ─────────────────────────────────────

// Dual-licence notice (LICENSING.md) and the full text of the GPL v3 (LICENSE).
class LicenseDialog : public QDialog
{
    Q_OBJECT
public:
    explicit LicenseDialog(QWidget* parent = nullptr);
};

// Table of the third-party components of this build, with the licence text of
// the selected one below it.
class ThirdPartyDialog : public QDialog
{
    Q_OBJECT
public:
    explicit ThirdPartyDialog(QWidget* parent = nullptr);
};
