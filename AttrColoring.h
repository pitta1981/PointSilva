#pragma once
#include "OocCloud.h"
#include <QString>
#include <cstdint>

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
};

// Fixed, UI-stable order: the menu is built by iterating this.
inline constexpr AttrField kAllAttrFields[] = {
    AttrField::Intensity,       AttrField::Classification,
    AttrField::ReturnNumber,    AttrField::NumberOfReturns,
    AttrField::ScanAngle,       AttrField::GpsTime,
    AttrField::UserData,        AttrField::PointSourceId,
    AttrField::Nir,             AttrField::ScanIndex,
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

// Decodes field `f` out of one raw attribute record belonging to `cloud`.
// `rec` must point at cloud.attrStride() bytes in the layout cloud.attrSchema()
// describes (the source LAS point record for RawLas, the packed canonical
// record for CanonicalE57 — see OocFormat.h). Returns 0 for a field the file
// does not carry; callers colouring a whole file should check
// attrFieldAvailable() once up front rather than per point.
double decodeAttrScalar(const OocCloud& cloud, const uint8_t* rec, AttrField f);

// Colour for an already-decoded value of a discrete field.
void discreteFieldColor(AttrField f, int64_t value, uint8_t& r, uint8_t& g, uint8_t& b);
