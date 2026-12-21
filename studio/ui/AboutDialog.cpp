#include "AboutDialog.h"
#include "LegalDialogs.h"
#include "PsVersion.h"
#include "SplashArt.h"
#include <QDialogButtonBox>
#include <QLabel>
#include <QPushButton>
#include <QVBoxLayout>

AboutDialog::AboutDialog(QWidget* parent) : QDialog(parent)
{
    setWindowTitle("About PointSilva Studio");
    setModal(true);

    // ── Picture ──────────────────────────────────────────────────────────────
    const QSize size  = SplashArt::fittingSize(screen());
    const qreal scale = qreal(size.width()) / SplashArt::kCanvas.width();
    auto* art = new QLabel;
    art->setFixedSize(size);
    art->setPixmap(SplashArt::render(size, devicePixelRatioF(), QString()));
    // The picture has rounded corners, meant for the frameless splash.
    QPalette back = art->palette();
    back.setColor(QPalette::Window, QColor::fromRgb(SplashArt::kBackDark));
    art->setPalette(back);
    art->setAutoFillBackground(true);

    // ── Version, over the picture: a real label, so it can be selected ───────
    const QRectF r = SplashArt::versionRect();
    auto* version = new QLabel(psver::fullString(), art);
    version->setFont(SplashArt::textFont(15 * scale, QFont::Medium));
    QPalette pal = version->palette();
    pal.setColor(QPalette::WindowText, QColor::fromRgb(SplashArt::kVersionText));
    version->setPalette(pal);
    version->setAutoFillBackground(false);
    version->setTextInteractionFlags(Qt::TextSelectableByMouse);
    version->setCursor(Qt::IBeamCursor);
    version->adjustSize();
    version->move(qRound(r.x() * scale),
                  qRound(r.center().y() * scale - version->height() / 2.0));

    // ── Buttons ──────────────────────────────────────────────────────────────
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close);
    buttons->button(QDialogButtonBox::Close)->setDefault(true);
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
    auto addButton = [&](const QString& text, auto open) {
        QPushButton* b = buttons->addButton(text, QDialogButtonBox::ActionRole);
        b->setAutoDefault(false);   // Close stays the one Enter presses
        connect(b, &QPushButton::clicked, this, open);
    };
    addButton("License…", [this] { LicenseDialog(this).exec(); });
    addButton("Third-party components…", [this] { ThirdPartyDialog(this).exec(); });
    buttons->setContentsMargins(16, 12, 16, 14);

    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(0);
    layout->addWidget(art);
    layout->addWidget(buttons);
    layout->setSizeConstraint(QLayout::SetFixedSize);
    buttons->button(QDialogButtonBox::Close)->setFocus();
}
