#import <AppKit/AppKit.h>
#include "MacTrackpad.h"

// NSEvent.pressedMouseButtons bit 0 = left button.
// It reflects the actual hardware state, bypassing Qt6's synthetic events.
bool macOSPhysicalLeftButtonDown()
{
    return (NSEvent.pressedMouseButtons & 1) != 0;
}
