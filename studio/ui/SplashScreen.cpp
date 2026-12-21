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

// The window system maps a window asynchronously: gives it up to `timeoutMs`.
void waitExposed(const QWidget* w, int timeoutMs)
{
    QElapsedTimer t;
    t.start();
    while (!(w->windowHandle() && w->windowHandle()->isExposed()) && t.elapsed() < timeoutMs)
        QApplication::processEvents(QEventLoop::AllEvents, 20);
}
}  // namespace

SplashScreen::SplashScreen()
    : QWidget(nullptr, Qt::SplashScreen | Qt::FramelessWindowHint | Qt::WindowStaysOnTopHint)
    , art_(artFor(QGuiApplication::primaryScreen()))
{
    setFixedSize(art_.deviceIndependentSize().toSize());
    if (const QScreen* s = QGuiApplication::primaryScreen())
        move(s->availableGeometry().center() - rect().center());
    setAttribute(Qt::WA_TranslucentBackground);      // rounded corners
    setAttribute(Qt::WA_QuitOnClose, false);
    setAttribute(Qt::WA_MacAlwaysShowToolWindow);    // or it vanishes when another app gets the focus
    qApp->installEventFilter(this);
}

void SplashScreen::present()
{
    show();
    raise();
    if (!shown_.isValid()) shown_.start();
    waitExposed(this, 500);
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

void SplashScreen::finish(QWidget* window)
{
    waitExposed(window, 1000);
    close();
}

void SplashScreen::paintEvent(QPaintEvent*)
{
    using namespace SplashArt;
    QPainter p(this);
    p.drawPixmap(0, 0, art_);
    p.setRenderHints(QPainter::Antialiasing | QPainter::TextAntialiasing);
    p.scale(qreal(width()) / kCanvas.width(), qreal(height()) / kCanvas.height());

    if (percent_ >= 0) {
        const QRectF track(kLeft, kBarTop, kBarWidth, kBarHeight);
        p.setPen(Qt::NoPen);
        p.setBrush(QColor::fromRgb(kTrack));
        p.drawRoundedRect(track, 2, 2);
        QRectF fill = track;
        fill.setWidth(kBarWidth * percent_ / 100.0);
        p.setBrush(QColor::fromRgb(kAccent));
        p.drawRoundedRect(fill, 2, 2);
    }
    if (!message_.isEmpty()) {
        const QFont f = textFont(kStatusPx, QFont::Normal);
        const QRectF box(kLeft, kStatusTop, kBarWidth, kStatusHeight);
        p.setFont(f);
        p.setPen(QColor::fromRgb(kSecondaryText));
        p.drawText(box, Qt::AlignLeft | Qt::AlignVCenter,
                    QFontMetricsF(f).elidedText(message_, Qt::ElideMiddle, box.width()));
    }
}

bool SplashScreen::eventFilter(QObject* obj, QEvent* ev)
{
    if (ev->type() == QEvent::Show && isVisible() && qobject_cast<QDialog*>(obj)) hide();
    return QWidget::eventFilter(obj, ev);
}
