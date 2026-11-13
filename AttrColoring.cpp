#include "AttrColoring.h"
#include "OocFormat.h"
#include <QObject>
#include <cstring>

// ─────────────────────────────────────────────────────────────────────────────
//  LAS record layout, by field
// ─────────────────────────────────────────────────────────────────────────────
//
//   Two groups, split at point format 6 (LAS 1.4's extended layout):
//
//     formats 0-5 (20-63 B records): byte 14 is a single flag byte (return# in
//     bits 0-2, #returns in bits 3-5), classification is byte 15, scan angle
//     rank is a signed byte at 16, user data at 17, point source ID at 18,
//     GPS time (if the format has it at all) at 20.
//
//     formats 6-10 (30-67 B records): byte 14 is return#/#returns (4 bits
//     each), byte 15 is classification/scanner-channel flags, classification
//     moves to 16, user data stays at 17, scan angle becomes a signed int16 at
//     18 (units of 0.006°, not whole degrees), point source ID moves to 20,
//     GPS time — now present in every extended format — sits at 22.
//
//   RGB's own offset (20/28/30 depending on format) is already known to the
//   rest of the codebase via CloudReader::rgbRecordOffset(); NIR, when present
//   (formats 8 and 10 only), sits 6 bytes after it — right where RGB's own
//   3×uint16 ends.

namespace {

bool isLegacyLasFormat(uint32_t fmt) { return fmt <= 5; }

bool lasHasGpsTime(uint32_t fmt)
{
    if (isLegacyLasFormat(fmt)) return fmt == 1 || fmt == 3 || fmt == 4 || fmt == 5;
    return true;   // every format 6-10 carries it
}

bool lasHasNir(uint32_t fmt) { return fmt == 8 || fmt == 10; }

// -1 for a field this format does not carry.
int lasFieldOffset(AttrField f, uint32_t fmt)
{
    const bool legacy = isLegacyLasFormat(fmt);
    switch (f) {
        case AttrField::Intensity:       return 12;
        case AttrField::ReturnNumber:
        case AttrField::NumberOfReturns: return 14;   // bit-packed; see decode below
        case AttrField::Classification:  return legacy ? 15 : 16;
        case AttrField::ScanAngle:       return legacy ? 16 : 18;
        case AttrField::UserData:        return 17;   // same byte in both groups
        case AttrField::PointSourceId:   return legacy ? 18 : 20;
        case AttrField::GpsTime:
            return lasHasGpsTime(fmt) ? (legacy ? 20 : 22) : -1;
        case AttrField::Nir:
            return lasHasNir(fmt) ? 36 : -1;
        default:
            return -1;   // ScanIndex: E57-only, not a LAS field
    }
}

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

bool attrFieldIsDiscrete(AttrField f)
{
    switch (f) {
        case AttrField::Classification:
        case AttrField::ReturnNumber:
        case AttrField::NumberOfReturns:
        case AttrField::ScanIndex:
        case AttrField::SourceFile:
            return true;
        default:
            return false;
    }
}

// Field availability for one record layout (a whole single-source file, or
// one source of a multi-source file).
static bool fieldAvailableFor(OocAttrSchema schema, uint32_t lasFormat, uint32_t canonMask,
                              AttrField f)
{
    if (schema == OocAttrSchema::RawLas) {
        switch (f) {
            case AttrField::Intensity:
            case AttrField::Classification:
            case AttrField::ReturnNumber:
            case AttrField::NumberOfReturns:
            case AttrField::ScanAngle:
            case AttrField::UserData:
            case AttrField::PointSourceId:
                return true;
            case AttrField::GpsTime: return lasHasGpsTime(lasFormat);
            case AttrField::Nir:     return lasHasNir(lasFormat);
            case AttrField::ScanIndex:
            case AttrField::SourceFile: return false;
        }
    }

    if (schema == OocAttrSchema::CanonicalE57) {
        const uint32_t m = canonMask;
        switch (f) {
            case AttrField::Intensity: return (m & E57F_Intensity) != 0;
            case AttrField::GpsTime:   return (m & E57F_TimeStamp) != 0;
            case AttrField::ReturnNumber:
            case AttrField::NumberOfReturns: return (m & E57F_Returns) != 0;
            case AttrField::ScanIndex: return (m & E57F_ScanIndex) != 0;
            // Classification, ScanAngle, UserData, PointSourceId, NIR have no
            // equivalent in the canonical E57 field set.
            default: return false;
        }
    }

    return false;
}

bool attrFieldAvailable(const OocCloud& cloud, AttrField f)
{
    if (!cloud.hasAttributes()) return false;

    if (cloud.attrSchema() == OocAttrSchema::Multi) {
        if (!cloud.isMultiSource()) return false;
        if (f == AttrField::SourceFile) return true;
        // Offered when ANY source carries it; the others decode as 0.
        for (const auto& d : cloud.sources())
            if (fieldAvailableFor(d.schema, d.lasPointFormat, d.canonFieldMask, f)) return true;
        return false;
    }
    return fieldAvailableFor(cloud.attrSchema(), cloud.lasPointFormat(),
                             cloud.canonFieldMask(), f);
}

static AttrDecoder makeDecoderFor(OocAttrSchema schema, uint32_t lasFormat, uint32_t canonMask,
                                  AttrField f)
{
    using Kind = AttrDecoder::Kind;
    AttrDecoder d;
    auto at = [&d](Kind k, int off) {
        if (off < 0) return;              // field absent: stays Kind::None → 0
        d.kind   = k;
        d.offset = static_cast<uint32_t>(off);
    };

    if (schema == OocAttrSchema::RawLas) {
        const uint32_t fmt = lasFormat;
        const bool legacy  = isLegacyLasFormat(fmt);

        switch (f) {
            case AttrField::ReturnNumber:
                at(Kind::Bits, 14);
                d.shift = 0;
                d.mask  = legacy ? 0x07 : 0x0F;
                break;
            case AttrField::NumberOfReturns:
                at(Kind::Bits, 14);
                d.shift = legacy ? 3 : 4;
                d.mask  = legacy ? 0x07 : 0x0F;
                break;
            case AttrField::ScanAngle:
                // Legacy: signed byte, whole degrees. Extended: signed int16 in
                // units of 0.006°  — the two are NOT interchangeable raw values.
                at(legacy ? Kind::I8 : Kind::I16Scaled, lasFieldOffset(f, fmt));
                d.scale = 0.006;
                break;
            case AttrField::Intensity:
            case AttrField::PointSourceId:
            case AttrField::Nir:
                at(Kind::U16, lasFieldOffset(f, fmt));
                break;
            case AttrField::Classification:
            case AttrField::UserData:
                at(Kind::U8, lasFieldOffset(f, fmt));
                break;
            case AttrField::GpsTime:
                at(Kind::F64, lasFieldOffset(f, fmt));
                break;
            default:
                break;                    // ScanIndex: E57-only, not a LAS field
        }
        return d;
    }

    if (schema == OocAttrSchema::CanonicalE57) {
        const uint32_t mask = canonMask;
        switch (f) {
            case AttrField::Intensity:
                at(Kind::F64, oocE57FieldOffset(mask, E57F_Intensity));
                break;
            case AttrField::GpsTime:
                at(Kind::F64, oocE57FieldOffset(mask, E57F_TimeStamp));
                break;
            case AttrField::ReturnNumber:
                at(Kind::I8, oocE57FieldOffset(mask, E57F_Returns));
                break;
            case AttrField::NumberOfReturns: {
                const int off = oocE57FieldOffset(mask, E57F_Returns);
                at(Kind::I8, off < 0 ? off : off + 1);
                break;
            }
            case AttrField::ScanIndex:
                at(Kind::U16, oocE57FieldOffset(mask, E57F_ScanIndex));
                break;
            default:
                break;
        }
        return d;
    }

    return d;
}

AttrDecoder makeAttrDecoder(const OocCloud& cloud, AttrField f)
{
    if (cloud.attrSchema() != OocAttrSchema::Multi)
        return makeDecoderFor(cloud.attrSchema(), cloud.lasPointFormat(),
                              cloud.canonFieldMask(), f);

    AttrDecoder d;
    if (!cloud.isMultiSource()) return d;
    if (f == AttrField::SourceFile) {
        d.kind   = AttrDecoder::Kind::U16;     // the source id itself, at offset 0
        d.offset = 0;
        return d;
    }
    auto subs = std::make_shared<std::vector<AttrDecoder>>();
    bool any = false;
    for (const auto& s : cloud.sources()) {
        subs->push_back(makeDecoderFor(s.schema, s.lasPointFormat, s.canonFieldMask, f));
        any |= subs->back().kind != AttrDecoder::Kind::None;
    }
    if (!any) return d;
    d.kind      = AttrDecoder::Kind::Multi;
    d.perSource = std::move(subs);
    return d;
}

double decodeAttrScalar(const OocCloud& cloud, const uint8_t* rec, AttrField f)
{
    return makeAttrDecoder(cloud, f)(rec);
}

void discreteFieldColor(AttrField f, int64_t value, uint8_t& r, uint8_t& g, uint8_t& b)
{
    if (f == AttrField::Classification) { classificationColor(value, r, g, b); return; }
    qualitativeColor(value, r, g, b);
}
