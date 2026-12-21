#pragma once
#include <QElapsedTimer>
#include <QPixmap>
#include <QWidget>

// ── Splash screen ────────────────────────────────────────────────────────────
//   Shown as soon as the GUI starts, before the file chooser, for at least
//   kSplashMinMs. It is always on top, so it hides by itself when a dialog
//   opens; a native file panel is not a QDialog the application sees being
//   shown, so the caller hides the splash before opening one.
//
//   Not a QSplashScreen: on macOS its show() blocks for a full second (Qt
//   6.12) before anything appears, which is most of the start-up time.
class SplashScreen : public QWidget
{
    Q_OBJECT
public:
    static constexpr int kSplashMinMs = 2000;

    SplashScreen();

    // Shows it (again) and returns once it is really on screen, so that it
    // stays readable while the caller blocks the event loop.
    void present();

    // Message, and a bar when `percent` (0–100) is a real measure of progress.
    // Pass -1 when there is none: only the message is shown.
    void setProgress(int percent, const QString& message);

    // Returns when kSplashMinMs have passed since it first appeared.
    void waitMinimum();

    // Closes it once `window`, already shown, is on screen.
    void finish(QWidget* window);

protected:
    void paintEvent(QPaintEvent*) override;
    bool eventFilter(QObject* obj, QEvent* ev) override;

private:
    QPixmap       art_;
    QElapsedTimer shown_;
    int           percent_ = -1;
    QString       message_;
};
