#pragma once

#ifdef __APPLE__
// Returns true only when the left mouse button is physically pressed
// (trackpad click or external mouse). Filters out the Qt6/macOS bug where
// merely touching the trackpad fires spurious LeftButtonDown VTK events.
bool macOSPhysicalLeftButtonDown();
#endif
