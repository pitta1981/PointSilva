#pragma once
#include "PointAttributes.h"
#include <QString>
#include <cstdint>

// ─────────────────────────────────────────────────────────────────────────────
//  AttrColoring — colouring the view by a per-point attribute
// ─────────────────────────────────────────────────────────────────────────────
//
//   The render path draws a node's Point3f array as before; in "colour by
//   attribute" mode each point's colour comes from a field decoded with
//   PointAttributes (PointSilva Core). This module is the presentation half: menu
//   text for each field and the palettes for discrete fields.

QString attrFieldLabel(AttrField f);     // menu text, e.g. "Classification"
QString attrFieldTooltip(AttrField f);   // one-line explanation of what it shows

// Colour for an already-decoded value of a discrete field.
void discreteFieldColor(AttrField f, int64_t value, uint8_t& r, uint8_t& g, uint8_t& b);
