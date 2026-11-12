// Drives PointCloudInteractorStyle with synthetic mouse events, wired to a
// LodManager the way MainWindow wires it, and counts renders / LOD modes.
#include "ICloudSource.h"
#include "InteractorStyle.h"
#include "LodManager.h"
#include <QCoreApplication>
#include <QElapsedTimer>
#include <vtkCallbackCommand.h>
#include <vtkCamera.h>
#include <vtkNew.h>
#include <vtkRenderWindow.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkRenderer.h>
#include <cmath>
#include <cstdio>

struct Ctx {
    LodManager* lod; vtkRenderWindow* win; PointCloudInteractorStyle* style;
    int renders = 0, interactFrames = 0, stillFrames = 0, starts = 0;
};
static void onRender(vtkObject*, unsigned long, void* cd, void*) { ++static_cast<Ctx*>(cd)->renders; }
static void onStart(vtkObject*, unsigned long, void* cd, void*) { ++static_cast<Ctx*>(cd)->starts; }
static void interacting(Ctx* c) { c->lod->setInteracting(true); c->lod->updateScene(); c->win->Render(); ++c->interactFrames; }
static void still(Ctx* c)       { QElapsedTimer t; t.start(); c->lod->setInteracting(false); c->lod->updateScene(); double a = t.nsecsElapsed()/1e6; t.restart(); c->win->Render(); ++c->stillFrames;
    std::printf("    [still frame: updateScene %.1f ms, render %.1f ms]\n", a, t.nsecsElapsed()/1e6); }
static void onInteract(vtkObject*, unsigned long, void* cd, void*) { interacting(static_cast<Ctx*>(cd)); }
static void onEnd(vtkObject*, unsigned long, void* cd, void*) {
    auto* c = static_cast<Ctx*>(cd);
    if (c->style->InWheelGesture()) interacting(c); else still(c);   // as MainWindow does
}

int main(int argc, char** argv)
{
    QCoreApplication app(argc, argv);
    QString err; auto cloud = openCloudSource(argv[1], &err); if (!cloud) return 1;
    vtkNew<vtkRenderer> ren; vtkNew<vtkRenderWindow> win; win->SetOffScreenRendering(1);
    win->AddRenderer(ren); win->SetSize(1280, 800);
    vtkNew<vtkRenderWindowInteractor> iren; iren->SetRenderWindow(win);
    vtkNew<PointCloudInteractorStyle> style; iren->SetInteractorStyle(style);
    const bool external = argc < 3 || std::atoi(argv[2]) != 0;
    style->SetExternalRender(external);

    const float* b0 = cloud->globalBmin(); const float* b1 = cloud->globalBmax();
    const double cx=(b0[0]+b1[0])*.5, cy=(b0[1]+b1[1])*.5, cz=(b0[2]+b1[2])*.5;
    const double diag = std::sqrt(std::pow(b1[0]-b0[0],2)+std::pow(b1[1]-b0[1],2)+std::pow(b1[2]-b0[2],2));
    auto* cam = ren->GetActiveCamera();
    cam->SetFocalPoint(cx, cy, cz); cam->SetPosition(cx, cy - diag*0.5, cz + diag*0.15); cam->SetViewUp(0,0,1);

    LodManager lod(cloud.get(), ren);
    lod.setStillBudget(8'000'000);
    Ctx c{ &lod, win, style };
    auto add = [&](vtkObject* o, unsigned long e, void (*f)(vtkObject*, unsigned long, void*, void*)) {
        vtkNew<vtkCallbackCommand> k; k->SetCallback(f); k->SetClientData(&c); o->AddObserver(e, k);
    };
    add(win, vtkCommand::StartEvent, onRender);
    add(iren, vtkCommand::StartInteractionEvent, onStart);
    add(iren, vtkCommand::InteractionEvent, onInteract);
    add(iren, vtkCommand::EndInteractionEvent, onEnd);
    iren->Initialize();
    lod.updateScene(); win->Render();
    { QElapsedTimer t; t.start(); while (t.elapsed() < 2500) { QCoreApplication::processEvents(QEventLoop::AllEvents, 20); } lod.updateScene(); win->Render(); }

    auto reset = [&] { c.renders = c.interactFrames = c.stillFrames = c.starts = 0; };
    auto show = [&](const char* what, int events, double ms) {
        std::printf("%-34s events=%-3d renders=%-3d interact frames=%-3d still frames=%-2d  %.1f ms/event  (drawn now: %d pts)\n",
                    what, events, c.renders, c.interactFrames, c.stillFrames, ms / events, lod.visiblePoints());
    };

    // Middle-button drag (pan): press, 30 moves, release. (The left button is
    // gated on a physical click on macOS.)
    reset(); QElapsedTimer t; t.start();
    iren->SetEventInformation(600, 400); iren->InvokeEvent(vtkCommand::MiddleButtonPressEvent);
    for (int i = 1; i <= 30; ++i) { iren->SetEventInformation(600 + 4*i, 400 + 2*i); iren->InvokeEvent(vtkCommand::MouseMoveEvent); }
    show("pan drag: 30 moves", 30, t.nsecsElapsed() / 1e6);
    reset(); t.restart();
    iren->InvokeEvent(vtkCommand::MiddleButtonReleaseEvent);
    show("pan drag: release", 1, t.nsecsElapsed() / 1e6);

    // Right-button drag (dolly).
    reset(); t.restart();
    iren->SetEventInformation(600, 400); iren->InvokeEvent(vtkCommand::RightButtonPressEvent);
    for (int i = 1; i <= 30; ++i) { iren->SetEventInformation(600, 400 + 3*i); iren->InvokeEvent(vtkCommand::MouseMoveEvent); }
    iren->InvokeEvent(vtkCommand::RightButtonReleaseEvent);
    show("dolly drag: 30 moves + release", 31, t.nsecsElapsed() / 1e6);

    // Scroll gesture: 20 wheel ticks.
    reset(); t.restart();
    for (int i = 0; i < 20; ++i) iren->InvokeEvent(i < 12 ? vtkCommand::MouseWheelForwardEvent : vtkCommand::MouseWheelBackwardEvent);
    show("wheel: 20 ticks", 20, t.nsecsElapsed() / 1e6);
    std::printf("  wheel: start-interaction events=%d, interactor EnableRender restored=%d, in-wheel flag now=%d\n",
                c.starts, int(iren->GetEnableRender()), int(style->InWheelGesture()));
    return 0;
}
