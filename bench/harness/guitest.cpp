// Real-window smoke test: builds the actual MainWindow, sends its VTK widget
// synthetic wheel and middle-button-drag events through Qt, then closes the
// window so the destructor path runs. Watch the [lod] lines (OOC_LOD_DEBUG=1).
#include "MainWindow.h"
#include <QApplication>
#include <QSurfaceFormat>
#include <QTimer>
#include <QWheelEvent>
#include <QMouseEvent>
#include <QVTKOpenGLNativeWidget.h>
#include <vtkGenericOpenGLRenderWindow.h>
#include <vtkCommand.h>
#include <vtkCallbackCommand.h>
#include <vtkNew.h>
#include <cstdio>

static int renders = 0, moves = 0, inters = 0, paints = 0, qmoves = 0, spont = 0;
#include <vtkRenderWindowInteractor.h>
#include <QEvent>
#include <map>
static std::map<int,int> evhist; static bool histOn = false;
struct PaintSpy : QObject { bool eventFilter(QObject*, QEvent* e) override { if (histOn) ++evhist[int(e->type())]; if (e->type() == QEvent::Paint || e->type() == QEvent::UpdateRequest) ++paints; if (e->type() == QEvent::MouseMove) { ++qmoves; if (e->spontaneous()) ++spont; } return false; } };
int main(int argc, char** argv)
{
    QSurfaceFormat fmt = QVTKOpenGLNativeWidget::defaultFormat();
    fmt.setSamples(0);
    QSurfaceFormat::setDefaultFormat(fmt);
    QApplication app(argc, argv);
    {
        MainWindow win(argv[1]);
        win.resize(1280, 800);
        win.show();
        auto* w = win.findChild<QVTKOpenGLNativeWidget*>();
        if (!w) { std::printf("no VTK widget\n"); return 1; }
        vtkNew<vtkCallbackCommand> cb;
        cb->SetCallback([](vtkObject*, unsigned long, void*, void*) { ++renders; });
        w->renderWindow()->AddObserver(vtkCommand::StartEvent, cb);
        vtkNew<vtkCallbackCommand> cm; cm->SetCallback([](vtkObject*, unsigned long, void*, void*) { ++moves; });
        w->interactor()->AddObserver(vtkCommand::MouseMoveEvent, cm);
        vtkNew<vtkCallbackCommand> ci; ci->SetCallback([](vtkObject*, unsigned long, void*, void*) { ++inters; });
        w->interactor()->AddObserver(vtkCommand::InteractionEvent, ci);
        PaintSpy spy; w->installEventFilter(&spy);

        int step = 0;
        QTimer t;
        QObject::connect(&t, &QTimer::timeout, [&] {
            const QPointF c(w->width() / 2.0, w->height() / 2.0);
            ++step;
            if (step == 40) { std::printf("-- 15 wheel ticks\n"); renders = 0; }
            if (step >= 40 && step < 55) {
                QWheelEvent ev(c, w->mapToGlobal(c), QPoint(0, 0), QPoint(0, 120), Qt::NoButton,
                               Qt::NoModifier, Qt::NoScrollPhase, false);
                QApplication::sendEvent(w, &ev);
            }
            if (step == 55) std::printf("-- wheel done: %d renders for 15 ticks\n", renders);
            if (step == 80) {
                std::printf("-- middle-button drag, 20 moves\n"); renders = 0; moves = inters = paints = qmoves = spont = 0; histOn = true;
                QMouseEvent ev(QEvent::MouseButtonPress, c, w->mapToGlobal(c), Qt::MiddleButton,
                               Qt::MiddleButton, Qt::NoModifier);
                QApplication::sendEvent(w, &ev);
            }
            if (step > 80 && step <= 100) {
                const QPointF p = c + QPointF(4.0 * (step - 80), 2.0 * (step - 80));
                QMouseEvent ev(QEvent::MouseMove, p, w->mapToGlobal(p), Qt::NoButton,
                               Qt::MiddleButton, Qt::NoModifier);
                QApplication::sendEvent(w, &ev);
            }
            if (step == 101) {
                std::printf("-- drag moves done: %d renders for 20 moves (Qt MouseMove events seen by the widget=%d of which from the real mouse=%d, InteractionEvent=%d, widget paints=%d)\n", renders, qmoves, spont, inters, paints); renders = 0;
                const QPointF p = c + QPointF(80, 40);
                QMouseEvent ev(QEvent::MouseButtonRelease, p, w->mapToGlobal(p), Qt::MiddleButton,
                               Qt::NoButton, Qt::NoModifier);
                QApplication::sendEvent(w, &ev);
                std::printf("-- release: %d render(s)\n", renders); histOn = false; std::printf("-- Qt event types seen by the widget during the drag:"); for (auto& kv : evhist) std::printf(" %d×%d", kv.first, kv.second); std::printf("\n");
            }
            if (step == 150) { std::printf("-- closing\n"); win.close(); }
        });
        t.start(20);
        app.exec();
    }
    std::printf("-- window destroyed cleanly\n");
    return 0;
}
