#include "InteractorStyle.h"
#ifdef __APPLE__
#  include "MacTrackpad.h"
#endif
#include <vtkObjectFactory.h>

vtkStandardNewMacro(PointCloudInteractorStyle)

#ifdef __APPLE__
// Qt6 on macOS fires LeftButtonDown from trackpad contact alone (no physical
// click). Guard with a direct OS query to ignore those synthetic events.
void PointCloudInteractorStyle::OnLeftButtonDown()
{
    if (!macOSPhysicalLeftButtonDown()) return;
    ++buttonsDown_;
    Superclass::OnLeftButtonDown();
}

void PointCloudInteractorStyle::OnMouseMove()
{
    if (buttonsDown_ > 0)
        Superclass::OnMouseMove();
}
#endif
