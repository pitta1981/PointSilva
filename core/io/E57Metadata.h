#pragma once

// ─────────────────────────────────────────────────────────────────────────────
//  E57Metadata — Data3D / Image2D headers ⇄ JSON
// ─────────────────────────────────────────────────────────────────────────────
//
//   An E57 file's per-point data is only half of what it carries. The other
//   half is structure: which scans exist, where each scanner stood, what its
//   intensity range was, whether the points sit on a regular row/column grid,
//   which photographs were taken from which pose. A viewer can ignore all of
//   it; a file that intends to be handed on cannot.
//
//   OOC1 v3 stores that structure twice, on purpose:
//
//     • the source XML section, byte for byte, as the 'E57X' blob — the
//       archival record, complete by construction, including vendor extensions
//       this code has never heard of;
//
//     • this JSON projection, as the 'E57S' / 'E57I' blobs — the operational
//       record, the subset an exporter can actually rebuild a file from.
//
//   Keeping both is what lets the exporter be honest: it reconstructs what it
//   understands and never pretends the XML's remainder came along for the ride.
//
//   Import and export share this one translation unit so the two directions
//   cannot drift. A field added to the writer but not the reader (or vice
//   versa) is a silent data loss that no test on either side alone would catch.

#ifdef HAVE_E57

// libE57Format's public header uses FLT_MAX / DBL_MAX. With some toolchain
// pairings (Homebrew LLVM 22's libc++ against the macOS 27 SDK) <cfloat> ends
// up defining neither once <cmath> has been included first: the SDK's math.h
// pulls <float.h> in "partial" mode, libc++'s wrapper latches its include
// guard on that, and the later full include is skipped. The compiler's own
// built-ins are the same values, so supply them if they are missing.
#include <cfloat>
#ifndef FLT_MAX
#  define FLT_MAX __FLT_MAX__
#endif
#ifndef DBL_MAX
#  define DBL_MAX __DBL_MAX__
#endif

#include <E57SimpleData.h>
#include <QJsonObject>

// ── Data3D (one scan) ────────────────────────────────────────────────────────
QJsonObject e57Data3DToJson(const e57::Data3D& scan);
void        e57Data3DFromJson(const QJsonObject& obj, e57::Data3D& scan);

// ── Image2D (one photograph and its camera model) ────────────────────────────
QJsonObject e57Image2DToJson(const e57::Image2D& img);
void        e57Image2DFromJson(const QJsonObject& obj, e57::Image2D& img);

#endif // HAVE_E57
