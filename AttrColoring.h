#pragma once
#include "OocCloud.h"
#include <QString>
#include <cstdint>
#include <cstring>
#include <memory>
#include <vector>

// ─────────────────────────────────────────────────────────────────────────────
//  AttrColoring — colouring the view by a per-point attribute
// ─────────────────────────────────────────────────────────────────────────────
//
//   OOC1 v3 stores per-point attributes (see OocCloud::attrSchema()), but
//   nothing about the RENDER path needs to know that: a node's Point3f array
//   is drawn exactly as before. This module is the one place that reaches
//   past it into the archive stream to answer a different question — "what
//   colour should this point be if I look at field X instead of RGB" — for
//   whichever fields the loaded file actually carries.
//
//   Two source schemas, one field list: RawLas exposes everything a LAS point
//   record can hold; CanonicalE57 exposes whatever a canonical E57 field mask
//   declares. A field either exists in the loaded file or it doesn't —
//   attrFieldAvailable() is what the "colour by" menu asks to decide what to
//   offer.

enum class AttrField {
    Intensity,
    Classification,     // LAS only
    ReturnNumber,
    NumberOfReturns,
    ScanAngle,           // LAS only
    GpsTime,
    UserData,            // LAS only
    PointSourceId,       // LAS only
    Nir,                 // LAS point formats 8 / 10 only
    ScanIndex,           // E57 only — which scan a point came from
    SourceFile,          // multi-source files only — which merged file a point came from
};

// Fixed, UI-stable order: the menu is built by iterating this.
inline constexpr AttrField kAllAttrFields[] = {
    AttrField::Intensity,       AttrField::Classification,
    AttrField::ReturnNumber,    AttrField::NumberOfReturns,
    AttrField::ScanAngle,       AttrField::GpsTime,
    AttrField::UserData,        AttrField::PointSourceId,
    AttrField::Nir,             AttrField::ScanIndex,
    AttrField::SourceFile,
};

QString attrFieldLabel(AttrField f);     // menu text, e.g. "Classification"
QString attrFieldTooltip(AttrField f);   // one-line explanation of what it shows

// Discrete fields (classification, return counts, scan index) get a fixed
// categorical palette; everything else gets a continuous ramp normalised to
// the range actually present in the current view.
bool attrFieldIsDiscrete(AttrField f);

// Whether `cloud` carries this field, given what it was imported with.
// False for every field on a cloud with no attributes at all (v1/v2 files,
// or a source this build could not read losslessly).
bool attrFieldAvailable(const OocCloud& cloud, AttrField f);

// ── AttrDecoder ──────────────────────────────────────────────────────────────
//   Where a field sits in a record, and how it is encoded, depends only on the
//   file and the field — not on the point. Resolving that once and then
//   decoding a few hundred thousand records with the result is what a frame
//   coloured by attribute needs; re-deriving it for every point (schema, point
//   format, offset table) cost more than the decode itself.
//
//   A default-constructed decoder, and the one built for a field the file does
//   not carry, yield 0 for every record.
//
//   Multi-source files: one decoder per source (the same field sits at a
//   different place in a LAS and an E57 record, or is absent), picked per
//   record by the u16 source id at its front and applied to the source's own
//   record behind the Multi header.
struct AttrDecoder {
    enum class Kind : uint8_t { None, U8, I8, U16, I16Scaled, F64, Bits, Multi };
    Kind     kind   = Kind::None;
    uint8_t  shift  = 0;        // Bits: value = (byte >> shift) & mask
    uint8_t  mask   = 0;
    uint32_t offset = 0;        // byte offset inside the record
    double   scale  = 1.0;      // I16Scaled
    std::shared_ptr<const std::vector<AttrDecoder>> perSource;   // Multi

    double operator()(const uint8_t* rec) const {
        const uint8_t* p = rec + offset;
        switch (kind) {
            case Kind::U8:   return *p;
            case Kind::I8:   return static_cast<double>(static_cast<int8_t>(*p));
            case Kind::U16:  { uint16_t v; std::memcpy(&v, p, 2); return v; }
            case Kind::I16Scaled: { int16_t v; std::memcpy(&v, p, 2); return v * scale; }
            case Kind::F64:  { double v; std::memcpy(&v, p, 8); return v; }
            case Kind::Bits: return (*p >> shift) & mask;
            case Kind::Multi: {
                uint16_t id; std::memcpy(&id, rec, 2);
                return id < perSource->size()
                    ? (*perSource)[id](rec + kOocMultiRecordHeader) : 0.0;
            }
            case Kind::None: break;
        }
        return 0.0;
    }
};
AttrDecoder makeAttrDecoder(const OocCloud& cloud, AttrField f);

// Decodes field `f` out of one raw attribute record belonging to `cloud`.
// `rec` must point at one record (see OocCloud::attrRecords) in the layout cloud.attrSchema()
// describes (the source LAS point record for RawLas, the packed canonical
// record for CanonicalE57 — see OocFormat.h). Returns 0 for a field the file
// does not carry; callers colouring a whole file should check
// attrFieldAvailable() once up front rather than per point — and, when
// decoding more than a handful of records, build an AttrDecoder once instead:
// this is makeAttrDecoder(cloud, f)(rec).
double decodeAttrScalar(const OocCloud& cloud, const uint8_t* rec, AttrField f);

// Colour for an already-decoded value of a discrete field.
void discreteFieldColor(AttrField f, int64_t value, uint8_t& r, uint8_t& g, uint8_t& b);
