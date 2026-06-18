#pragma once
#include <vtkInteractorStyleTrackballCamera.h>
#include <functional>

// ── PointCloudInteractorStyle ────────────────────────────────────────────────
//   Standard trackball camera navigation.
//   Lasso drawing is handled by LassoOverlay (a Qt overlay widget) so that
//   mouse events come from a single, ordered Qt source with no VTK re-renders
//   during capture.
class PointCloudInteractorStyle : public vtkInteractorStyleTrackballCamera
{
public:
    static PointCloudInteractorStyle* New();
    vtkTypeMacro(PointCloudInteractorStyle, vtkInteractorStyleTrackballCamera)

#ifdef __APPLE__
    void OnLeftButtonDown() override;
    void OnMouseMove()      override;
#endif

protected:
    PointCloudInteractorStyle() = default;
    ~PointCloudInteractorStyle() override = default;

private:
#ifdef __APPLE__
    int buttonsDown_ = 0;
#endif
};
