#pragma once
#include <QString>

// ── Version of this build ────────────────────────────────────────────────────
//   The first group is generated at build time (cmake/PsVersion.cmake).
namespace psver {

QString version();       // "1.0.0", from project(PointSilva VERSION …)
QString buildNumber();   // CI run number; empty for a local build
QString gitHash();       // short commit hash; empty outside a git checkout
bool    gitDirty();      // built with uncommitted changes to tracked files
QString buildDate();     // "yyyy-mm-dd", UTC

// "Version 1.0.0 · build 42" in CI, "Version 1.0.0 · 1a2b3c4d*" locally
// (* = uncommitted changes).
QString shortString();

// Everything known about the build, for bug reports:
// "Version 1.0.0 · build 42 · 1a2b3c4d · 2026-12-21".
QString fullString();

// Copyright and licence lines, as shown in the splash footer.
QString copyrightLine();
QString licenseLine();

}  // namespace psver
