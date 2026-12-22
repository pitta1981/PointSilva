#pragma once
#include <QColor>
#include <QFont>
#include <QPixmap>
#include <QRectF>
#include <QSize>
#include <QString>

class QScreen;

// ── Brand artwork shared by the splash screen and the About window ───────────
//   One place for the picture, the product / version row, the colours and the
//   fonts. Everything is laid out on a 960 × 560 canvas (the mockup's) and
//   scaled as a whole.
//
//   The background comes from studio/branding/splash_studio@2x.png and the text
//   font from studio/branding/fonts. Both are optional at build time: without
//   them a plain background and the system font are used.
namespace SplashArt {

inline constexpr QSize kCanvas{960, 560};

inline constexpr QRgb kAccent        = 0xFFF2A23A;   // Studio (Core: 0xFF7FE3E0)
inline constexpr QRgb kSilva         = 0xFF8FD9C2;
inline constexpr QRgb kText          = 0xFFF4F5F2;
inline constexpr QRgb kVersionText   = 0xFFC9CEDA;
inline constexpr QRgb kSecondaryText = 0xFFA9B0C0;
inline constexpr QRgb kFooterText    = 0xFF8A92A6;
inline constexpr QRgb kSeparator     = 0xFF5B6275;
inline constexpr QRgb kTrack         = 0xFF2E3343;
inline constexpr QRgb kBackDark      = 0xFF15171F;
inline constexpr QRgb kBackLight     = 0xFF2A2E40;

inline constexpr qreal kLeft = 64;   // left margin of every text line

// The canvas size, or 720 × 420 on a screen too small for it.
QSize fittingSize(const QScreen* screen);

// Background and product row at `size` (logical px). An empty `version` leaves
// its place free, for a caller that puts a widget at versionRect().
QPixmap render(QSize size, qreal devicePixelRatio, const QString& version);

QFont  textFont(qreal pixelSize, QFont::Weight weight);   // brand font
QRectF versionRect();                                     // canvas coordinates

}  // namespace SplashArt
