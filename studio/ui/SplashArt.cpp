#include "SplashArt.h"
#include "PsVersion.h"
#include <QFile>
#include <QFontDatabase>
#include <QFontMetricsF>
#include <QImage>
#include <QMap>
#include <QPainter>
#include <QPainterPath>
#include <QRadialGradient>
#include <QScreen>

namespace {

constexpr qreal kRowTop    = 146;   // product / version row
constexpr qreal kRowHeight = 18;
constexpr qreal kRowGap    = 14;    // label | separator | version
constexpr qreal kTracking  = 4.8;   // letter spacing of the product label
constexpr int   kRowPx     = 15;

const QString kProduct = QStringLiteral("STUDIO");

// Family names of the bundled fonts, by weight. A static font file may
// register as "Inter" or as "Inter Medium" depending on the platform's font
// engine, so the name is the one Qt reports rather than an assumed one.
const QMap<int, QString>& bundledFamilies()
{
    static const QMap<int, QString> families = [] {
        QMap<int, QString> m;
        const std::pair<int, const char*> files[] = {
            {QFont::Normal,   ":/branding/fonts/Inter-Regular.ttf"},
            {QFont::Medium,   ":/branding/fonts/Inter-Medium.ttf"},
            {QFont::DemiBold, ":/branding/fonts/Inter-SemiBold.ttf"},
        };
        for (const auto& [weight, path] : files) {
            if (!QFile::exists(path)) continue;   // built without the fonts
            const QStringList f =
                QFontDatabase::applicationFontFamilies(QFontDatabase::addApplicationFont(path));
            if (!f.isEmpty()) m.insert(weight, f.first());
        }
        return m;
    }();
    return families;
}

QFont productFont()
{
    QFont f = SplashArt::textFont(kRowPx, QFont::DemiBold);
    f.setLetterSpacing(QFont::AbsoluteSpacing, kTracking);
    return f;
}

qreal separatorX()
{
    return SplashArt::kLeft + QFontMetricsF(productFont()).horizontalAdvance(kProduct) + kRowGap;
}

// Stand-in for a build without the PNG: same layout, no illustration.
void paintFallbackBackground(QPainter& p)
{
    using namespace SplashArt;
    QRadialGradient g(710.4, 246.4, 776.6);
    g.setColorAt(0,    QColor::fromRgb(kBackLight));
    g.setColorAt(0.62, QColor::fromRgb(kBackDark));
    g.setColorAt(1,    QColor::fromRgb(kBackDark));
    p.setPen(Qt::NoPen);
    p.setBrush(g);
    p.drawRoundedRect(QRectF(QPointF(0, 0), QSizeF(kCanvas)), 16, 16);

    const QFont point = textFont(64, QFont::Medium);
    const QFont silva = textFont(64, QFont::DemiBold);
    const QRectF line(kLeft, 56, kCanvas.width() - 2 * kLeft, 80);
    p.setFont(point);
    p.setPen(QColor::fromRgb(kText));
    p.drawText(line, Qt::AlignLeft | Qt::AlignVCenter, "Point");
    p.setFont(silva);
    p.setPen(QColor::fromRgb(kSilva));
    p.drawText(line.adjusted(QFontMetricsF(point).horizontalAdvance("Point"), 0, 0, 0),
               Qt::AlignLeft | Qt::AlignVCenter, "Silva");

    p.setPen(QPen(QColor::fromRgb(kSilva), 4, Qt::SolidLine, Qt::RoundCap));
    p.drawLine(QPointF(kLeft, 186), QPointF(428, 186));

    p.setFont(textFont(12, QFont::Normal));
    p.setPen(QColor::fromRgb(kFooterText));
    p.drawText(QRectF(kLeft, 477, 500, 16), Qt::AlignLeft | Qt::AlignVCenter, psver::copyrightLine());
    p.drawText(QRectF(kLeft, 495, 500, 16), Qt::AlignLeft | Qt::AlignVCenter, psver::licenseLine());
}

}  // namespace

namespace SplashArt {

QSize fittingSize(const QScreen* screen)
{
    if (!screen) return kCanvas;
    const QSize avail = screen->availableSize();
    // Room for a title bar and the About window's button row.
    return avail.width() < kCanvas.width() + 40 || avail.height() < kCanvas.height() + 140
        ? QSize(720, 420) : kCanvas;
}

QFont textFont(qreal pixelSize, QFont::Weight weight)
{
    QFont f;   // the application font when no brand font is bundled
    if (const QString family = bundledFamilies().value(weight); !family.isEmpty())
        f.setFamilies({family});
    f.setPixelSize(qRound(pixelSize));
    f.setWeight(weight);
    return f;
}

QRectF versionRect()
{
    const qreal x = separatorX() + 1 + kRowGap;
    return {x, kRowTop, kCanvas.width() - kLeft - x, kRowHeight};
}

QPixmap render(QSize size, qreal dpr, const QString& version)
{
    QPixmap out(size * dpr);
    out.setDevicePixelRatio(dpr);
    out.fill(Qt::transparent);

    QPainter p(&out);
    p.setRenderHints(QPainter::Antialiasing | QPainter::TextAntialiasing
                     | QPainter::SmoothPixmapTransform);

    QImage art(":/branding/splash_studio@2x.png");
    if (!art.isNull()) {
        // Scaled once with filtering, to exactly the device pixels it covers.
        art.setDevicePixelRatio(1);
        art = art.scaled(out.size(), Qt::IgnoreAspectRatio, Qt::SmoothTransformation);
        art.setDevicePixelRatio(dpr);
        p.drawImage(QPointF(0, 0), art);
    }
    p.scale(qreal(size.width()) / kCanvas.width(), qreal(size.height()) / kCanvas.height());
    if (art.isNull()) paintFallbackBackground(p);

    p.setFont(productFont());
    p.setPen(QColor::fromRgb(kAccent));
    p.drawText(QRectF(kLeft, kRowTop, 200, kRowHeight), Qt::AlignLeft | Qt::AlignVCenter, kProduct);
    p.fillRect(QRectF(separatorX(), kRowTop + 1, 1, kRowHeight - 2), QColor::fromRgb(kSeparator));
    if (!version.isEmpty()) {
        p.setFont(textFont(kRowPx, QFont::Medium));
        p.setPen(QColor::fromRgb(kVersionText));
        p.drawText(versionRect(), Qt::AlignLeft | Qt::AlignVCenter, version);
    }
    return out;
}

}  // namespace SplashArt
