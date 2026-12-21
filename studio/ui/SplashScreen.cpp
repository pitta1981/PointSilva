#include "SplashScreen.h"
#include "PsVersion.h"
#include "SplashArt.h"
#include <QApplication>
#include <QDialog>
#include <QEvent>
#include <QEventLoop>
#include <QPainter>
#include <QScreen>
#include <QTimer>
#include <QWindow>

namespace {
constexpr qreal kBarTop       = 420;
constexpr qreal kBarWidth     = 340;
constexpr qreal kBarHeight    = 4;
constexpr qreal kStatusTop    = 434;
constexpr qreal kStatusHeight = 16;
constexpr int   kStatusPx     = 13;

QPixmap artFor(const QScreen* screen)
{
    return SplashArt::render(SplashArt::fittingSize(screen),
                             screen ? screen->devicePixelRatio() : 1.0, psver::shortString());
}
}  // namespace

SplashScreen::SplashScreen()
    : QSplashScreen(artFor(QGuiApplication::primaryScreen()), Qt::WindowStaysOnTopHint)
{
    setAttribute(Qt::WA_TranslucentBackground);      // rounded corners
    setAttribute(Qt::WA_QuitOnClose, false);
    qApp->installEventFilter(this);
}

void SplashScreen::present()
{
    show();
    raise();
    if (!shown_.isValid()) shown_.start();
    // The window system maps the window asynchronously: let it, briefly.
    QElapsedTimer t;
    t.start();
    while (!(windowHandle() && windowHandle()->isExposed()) && t.elapsed() < 500)
        QApplication::processEvents(QEventLoop::AllEvents, 20);
    repaint();
    QApplication::processEvents();
}

void SplashScreen::setProgress(int percent, const QString& message)
{
    percent_ = percent < 0 ? -1 : qMin(percent, 100);
    message_ = message;
    if (isVisible()) {
        repaint();
        QApplication::processEvents();
    }
}

void SplashScreen::waitMinimum()
{
    const qint64 left = shown_.isValid() ? kSplashMinMs - shown_.elapsed() : 0;
    if (left <= 0) return;
    QEventLoop loop;
    QTimer::singleShot(left, Qt::PreciseTimer, &loop, &QEventLoop::quit);
    loop.exec();
}

void SplashScreen::drawContents(QPainter* p)
{
    using namespace SplashArt;
    p->save();
    p->setRenderHints(QPainter::Antialiasing | QPainter::TextAntialiasing);
    p->scale(qreal(width()) / kCanvas.width(), qreal(height()) / kCanvas.height());

    if (percent_ >= 0) {
        const QRectF track(kLeft, kBarTop, kBarWidth, kBarHeight);
        p->setPen(Qt::NoPen);
        p->setBrush(QColor::fromRgb(kTrack));
        p->drawRoundedRect(track, 2, 2);
        QRectF fill = track;
        fill.setWidth(kBarWidth * percent_ / 100.0);
        p->setBrush(QColor::fromRgb(kAccent));
        p->drawRoundedRect(fill, 2, 2);
    }
    if (!message_.isEmpty()) {
        const QFont f = textFont(kStatusPx, QFont::Normal);
        const QRectF box(kLeft, kStatusTop, kBarWidth, kStatusHeight);
        p->setFont(f);
        p->setPen(QColor::fromRgb(kSecondaryText));
        p->drawText(box, Qt::AlignLeft | Qt::AlignVCenter,
                    QFontMetricsF(f).elidedText(message_, Qt::ElideMiddle, box.width()));
    }
    p->restore();
}

bool SplashScreen::eventFilter(QObject* obj, QEvent* ev)
{
    if (ev->type() == QEvent::Show && isVisible() && qobject_cast<QDialog*>(obj)) hide();
    return QSplashScreen::eventFilter(obj, ev);
}
