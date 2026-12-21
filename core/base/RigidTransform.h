#pragma once
#include <array>
#include <string>

// ─────────────────────────────────────────────────────────────────────────────
//  RigidTransform — rigid motion of a point cloud in double precision
// ─────────────────────────────────────────────────────────────────────────────
//
//   The transform a registered source carries in an OOC1 file (append, export
//   in aligned or original coordinates) and the result of an alignment. Only
//   the value type and its text form live here; how a transform is ESTIMATED
//   (pairs, G-ICP) is processing and lives in the viewer's Registration.

struct Vec3d { double x = 0, y = 0, z = 0; };

// Rigid motion  y = R·x + t.
struct Rigid3d {
    double R[3][3] = { {1, 0, 0}, {0, 1, 0}, {0, 0, 1} };
    double t[3]    = { 0, 0, 0 };

    Vec3d   apply(const Vec3d& p) const;
    Rigid3d inverse() const;
    Rigid3d operator*(const Rigid3d& o) const;   // this ∘ o (o first)
    static Rigid3d translation(double x, double y, double z);
    // Row-major 4×4 (the layout of vtkMatrix4x4 and of the Rust importer).
    std::array<double, 16> toMatrix() const;
    static bool fromMatrix(const double m[16], Rigid3d& out);   // false if not rigid
    // Rotation angle in degrees and translation length, for reporting.
    double angleDeg() const;
    double translationNorm() const;
};

// The row-major 4×4 as text — four lines of four numbers at full precision —
// and back from 16 numbers with any separators (false if not rigid). The
// format of the matrix files the alignment window and the command line read
// and write (--transform-file, --init-file).
std::string rigidToText(const Rigid3d& T);
bool rigidFromText(const std::string& text, Rigid3d& out);
