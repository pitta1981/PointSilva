#include "AttrColoring.h"
#include <QObject>

namespace {

// ── Categorical palette ──────────────────────────────────────────────────────
//   A qualitative (not ordered) set of hues, cycled by value. Used directly for
//   ReturnNumber/NumberOfReturns/ScanIndex, and as the fallback for any
//   classification code this build has no specific colour for.
void qualitativeColor(int64_t value, uint8_t& r, uint8_t& g, uint8_t& b)
{
    static constexpr uint8_t kPalette[12][3] = {
        {31,119,180}, {255,127,14}, { 44,160, 44}, {214, 39, 40},
        {148,103,189}, {140, 86, 75}, {227,119,194}, {127,127,127},
        {188,189, 34}, { 23,190,207}, {255,187,120}, {152,223,138},
    };
    const int idx = static_cast<int>(((value % 12) + 12) % 12);
    r = kPalette[idx][0]; g = kPalette[idx][1]; b = kPalette[idx][2];
}

// ASPRS standard LAS classification codes 0-18 (LAS 1.4 R15, table 17). Codes
// outside this range — vendor-extended classes go up to 255 — fall back to
// the qualitative palette above, keyed by the code itself, so they still get
// a stable, distinguishable colour without this table having to know their
// meaning.
void classificationColor(int64_t code, uint8_t& r, uint8_t& g, uint8_t& b)
{
    switch (code) {
        case  0: r=120; g=120; b=120; return;   // created, never classified
        case  1: r=200; g=200; b=200; return;   // unclassified
        case  2: r=145; g=105; b= 60; return;   // ground
        case  3: r=170; g=220; b=120; return;   // low vegetation
        case  4: r=100; g=190; b= 90; return;   // medium vegetation
        case  5: r= 40; g=140; b= 40; return;   // high vegetation
        case  6: r=230; g=130; b= 40; return;   // building
        case  7: r=255; g=  0; b=255; return;   // low point (noise)
        case  8: r=170; g= 90; b=200; return;   // model key-point / reserved
        case  9: r= 40; g= 90; b=220; return;   // water
        case 10: r= 90; g= 90; b= 90; return;   // rail
        case 11: r= 60; g= 60; b= 60; return;   // road surface
        case 13: r=230; g=220; b= 40; return;   // wire guard
        case 14: r=230; g=220; b= 40; return;   // wire conductor
        case 15: r=230; g=150; b= 40; return;   // transmission tower
        case 17: r=110; g=140; b=170; return;   // bridge deck
        case 18: r=220; g= 30; b= 30; return;   // high noise
        default: qualitativeColor(code, r, g, b); return;
    }
}

} // namespace

// ─────────────────────────────────────────────────────────────────────────────

QString attrFieldLabel(AttrField f)
{
    switch (f) {
        case AttrField::Intensity:       return QObject::tr("Intensity");
        case AttrField::Classification:  return QObject::tr("Classification");
        case AttrField::ReturnNumber:    return QObject::tr("Return number");
        case AttrField::NumberOfReturns: return QObject::tr("Number of returns");
        case AttrField::ScanAngle:       return QObject::tr("Scan angle");
        case AttrField::GpsTime:         return QObject::tr("GPS time");
        case AttrField::UserData:        return QObject::tr("User data");
        case AttrField::PointSourceId:   return QObject::tr("Point source ID");
        case AttrField::Nir:             return QObject::tr("Near-infrared (NIR)");
        case AttrField::ScanIndex:       return QObject::tr("Scan index");
        case AttrField::SourceFile:      return QObject::tr("Source file");
    }
    return {};
}

QString attrFieldTooltip(AttrField f)
{
    switch (f) {
        case AttrField::Intensity:
            return QObject::tr("Return pulse strength, as recorded by the sensor.");
        case AttrField::Classification:
            return QObject::tr("ASPRS classification code (ground, vegetation, "
                               "building, water, …), shown as a fixed colour per code.");
        case AttrField::ReturnNumber:
            return QObject::tr("Which return this point is, for multi-return pulses "
                               "(1st, 2nd, …), shown as a fixed colour per value.");
        case AttrField::NumberOfReturns:
            return QObject::tr("Total returns for this point's pulse, shown as a "
                               "fixed colour per value.");
        case AttrField::ScanAngle:
            return QObject::tr("Off-nadir scan angle at the moment of capture.");
        case AttrField::GpsTime:
            return QObject::tr("Acquisition timestamp — useful for spotting flight "
                               "lines or scan boundaries.");
        case AttrField::UserData:
            return QObject::tr("Free-form per-point byte; meaning is source-specific.");
        case AttrField::PointSourceId:
            return QObject::tr("Which flight line / scan the point came from, shown "
                               "as a fixed colour per value.");
        case AttrField::Nir:
            return QObject::tr("Near-infrared reflectance (LAS point formats 8/10 only).");
        case AttrField::ScanIndex:
            return QObject::tr("Which E57 scan the point came from, shown as a fixed "
                               "colour per scan.");
        case AttrField::SourceFile:
            return QObject::tr("Which of the merged files the point came from, shown "
                               "as a fixed colour per file.");
    }
    return {};
}

void discreteFieldColor(AttrField f, int64_t value, uint8_t& r, uint8_t& g, uint8_t& b)
{
    if (f == AttrField::Classification) { classificationColor(value, r, g, b); return; }
    qualitativeColor(value, r, g, b);
}
