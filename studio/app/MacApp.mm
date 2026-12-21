#include "MacApp.h"
#import <AppKit/AppKit.h>

void macBringAppToFront()
{
    @autoreleasepool {
        if ([NSApp activationPolicy] != NSApplicationActivationPolicyRegular)
            [NSApp setActivationPolicy:NSApplicationActivationPolicyRegular];
        if (@available(macOS 14.0, *))
            [NSApp activate];
        else
            [NSApp activateIgnoringOtherApps:YES];
    }
}
