#pragma once
#include <vtkInteractorStyleTrackballCamera.h>
#include <functional>

// ── PointCloudInteractorStyle ────────────────────────────────────────────────
//   Standard trackball camera navigation.
//   Lasso drawing is handled by LassoOverlay (a Qt overlay widget) so that
//   mouse events come from a single, ordered Qt source with no VTK re-renders
//   during capture.
//
//   Two things differ from the stock style, both about not drawing more than
//   once per camera change:
//
//   • External rendering. The stock style renders by itself after moving the
//     camera, THEN fires InteractionEvent — to which the application reacts by
//     re-picking the LOD and rendering again. That is two full renders of the
//     cloud per mouse move (and the first one shows the camera already moved
//     over geometry chosen for the previous position). With
//     SetExternalRender(true) the style's own render is suppressed and the
//     observer's render is the only one.
//
//   • Duplicate moves. Qt pairs every MouseMove with a HoverMove at the same
//     position and VTK's adapter forwards both; the second one is dropped here
//     (see OnMouseMove) instead of re-running camera, LOD and render for a
//     motion of zero pixels.
//
//   • Wheel zoom. Each wheel tick is a complete Start/End interaction to the
//     stock style, so an observer that refines to full quality on
//     EndInteractionEvent would rebuild the still-mode cloud on every tick of
//     a scroll gesture. InWheelGesture() lets it tell the two apart and treat
//     a tick as one more frame of an interaction in progress.
class PointCloudInteractorStyle : public vtkInteractorStyleTrackballCamera
{
public:
    static PointCloudInteractorStyle* New();
    vtkTypeMacro(PointCloudInteractorStyle, vtkInteractorStyleTrackballCamera)

    void SetExternalRender(bool on) { externalRender_ = on; }
    bool GetExternalRender() const  { return externalRender_; }

    // True while a mouse-wheel tick is being processed, i.e. inside the
    // Start/End interaction events that tick generates.
    bool InWheelGesture() const { return inWheel_; }

    void OnMouseMove()           override;
    void OnLeftButtonDown()      override;
    void OnLeftButtonUp()        override;
    void OnMiddleButtonUp()      override;
    void OnRightButtonUp()       override;
    void OnMouseWheelForward()   override;
    void OnMouseWheelBackward()  override;

protected:
    PointCloudInteractorStyle() = default;
    ~PointCloudInteractorStyle() override = default;

private:
    // Runs fn with the interactor's own Render() turned into a no-op (when
    // external rendering is on), restoring the previous setting afterwards.
    template <class Fn> void withoutStyleRender(Fn&& fn);

    bool externalRender_ = false;
    bool inWheel_        = false;
#ifdef __APPLE__
    int  buttonsDown_    = 0;
#endif
};
