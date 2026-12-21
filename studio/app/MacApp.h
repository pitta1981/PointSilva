#pragma once

#ifdef __APPLE__
// Makes the process a regular, foreground application and activates it.
//
// PointSilvaStudio is usually run as a bare executable from a terminal (VS Code's,
// for one), not as an .app bundle launched by the Finder. Such a process
// starts in the background, and a native panel opened before it owns any
// window can end up behind the terminal or never come forward — the reason
// the startup file dialog used to be Qt's own widget dialog. Calling this
// first lets the startup dialog be the native one, which also copes with
// cloud-backed folders (OneDrive, iCloud) that make Qt's dialog block.
void macBringAppToFront();
#endif
