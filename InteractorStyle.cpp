#include "InteractorStyle.h"
#ifdef __APPLE__
#  include "MacTrackpad.h"
#endif
#include <vtkObjectFactory.h>
#include <vtkRenderWindowInteractor.h>

vtkStandardNewMacro(PointCloudInteractorStyle)

template <class Fn>
void PointCloudInteractorStyle::withoutStyleRender(Fn&& fn)
{
    vtkRenderWindowInteractor* rwi = this->Interactor;
    if (!rwi || !externalRender_) { fn(); return; }

    // vtkRenderWindowInteractor::Render() is what the style calls after it has
    // moved the camera; EnableRender gates exactly that call and nothing else
    // (a direct vtkRenderWindow::Render(), which is what the application's
    // observers use, is unaffected).
    const bool was = rwi->GetEnableRender();
    rwi->EnableRenderOff();
    fn();
    rwi->SetEnableRender(was);
}

void PointCloudInteractorStyle::OnLeftButtonDown()
{
#ifdef __APPLE__
    // Qt6 on macOS fires LeftButtonDown from trackpad contact alone (no physical
    // click). Guard with a direct OS query to ignore those synthetic events.
    if (!macOSPhysicalLeftButtonDown()) return;
    ++buttonsDown_;
#endif
    Superclass::OnLeftButtonDown();
}

void PointCloudInteractorStyle::OnMouseMove()
{
#ifdef __APPLE__
    // Nothing to do until a real button press has started a camera motion.
    // (State covers the middle/right buttons, which the left-button counter
    // above knows nothing about.)
    if (buttonsDown_ <= 0 && this->State == VTKIS_NONE) return;
#endif
    // A move that did not move: nothing for the camera to do, so nothing to
    // redraw. This is not a corner case — Qt follows every MouseMove it
    // delivers to a hover-enabled widget (which the VTK widget is) with a
    // HoverMove at the same position, and VTK's Qt adapter turns both into a
    // mouse-move event. Left alone, every physical mouse move during a drag
    // ran the whole pipeline twice: camera motion by zero pixels, LOD
    // re-evaluation, and a full render of the cloud.
    if (this->State != VTKIS_NONE && this->Interactor) {
        const int* now  = this->Interactor->GetEventPosition();
        const int* last = this->Interactor->GetLastEventPosition();
        if (now[0] == last[0] && now[1] == last[1]) return;
    }
    withoutStyleRender([this] { Superclass::OnMouseMove(); });
}

void PointCloudInteractorStyle::OnLeftButtonUp()
{
    withoutStyleRender([this] { Superclass::OnLeftButtonUp(); });
}

void PointCloudInteractorStyle::OnMiddleButtonUp()
{
    withoutStyleRender([this] { Superclass::OnMiddleButtonUp(); });
}

void PointCloudInteractorStyle::OnRightButtonUp()
{
    withoutStyleRender([this] { Superclass::OnRightButtonUp(); });
}

void PointCloudInteractorStyle::OnMouseWheelForward()
{
    inWheel_ = true;
    withoutStyleRender([this] { Superclass::OnMouseWheelForward(); });
    inWheel_ = false;
}

void PointCloudInteractorStyle::OnMouseWheelBackward()
{
    inWheel_ = true;
    withoutStyleRender([this] { Superclass::OnMouseWheelBackward(); });
    inWheel_ = false;
}
