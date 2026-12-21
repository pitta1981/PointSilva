#include "PointAttributes.h"
#include "OocFormat.h"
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

} // namespace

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
