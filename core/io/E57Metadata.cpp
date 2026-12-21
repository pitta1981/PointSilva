#include "E57Metadata.h"

#ifdef HAVE_E57

#include <QJsonArray>
#include <QString>

// ── Small field helpers ──────────────────────────────────────────────────────
//
//   Every getter takes the value already in the destination struct as its
//   default. That matters: libE57Format's structs are initialised to
//   format-specific sentinels (FLOAT_MAX for "temperature not recorded",
//   DOUBLE_MIN/MAX for open bounds), and a JSON round trip that substituted 0
//   for a missing key would turn "unknown" into a specific, wrong measurement.

namespace {

QString qs(const e57::ustring& s) { return QString::fromStdString(s); }

e57::ustring us(const QJsonObject& o, const char* k, const e57::ustring& dflt = {})
{
    const auto v = o.value(QLatin1String(k));
    return v.isString() ? v.toString().toStdString() : dflt;
}

double dbl(const QJsonObject& o, const char* k, double dflt)
{
    const auto v = o.value(QLatin1String(k));
    return v.isDouble() ? v.toDouble() : dflt;
}

float flt(const QJsonObject& o, const char* k, float dflt)
{
    const auto v = o.value(QLatin1String(k));
    return v.isDouble() ? static_cast<float>(v.toDouble()) : dflt;
}

// int64 via double loses exactness past 2^53. Point counts and index bounds
// stay far below that, but timestamps-as-integers and row counts on synthetic
// data need not, so integers travel as strings.
int64_t i64(const QJsonObject& o, const char* k, int64_t dflt)
{
    const auto v = o.value(QLatin1String(k));
    if (v.isString()) { bool ok = false; const auto n = v.toString().toLongLong(&ok); return ok ? n : dflt; }
    if (v.isDouble()) return static_cast<int64_t>(v.toDouble());
    return dflt;
}

bool bl(const QJsonObject& o, const char* k, bool dflt = false)
{
    const auto v = o.value(QLatin1String(k));
    return v.isBool() ? v.toBool() : dflt;
}

QJsonValue i64v(int64_t v) { return QJsonValue(QString::number(v)); }

// ── Composite structures ─────────────────────────────────────────────────────

QJsonObject dateTimeToJson(const e57::DateTime& dt)
{
    QJsonObject o;
    o["dateTimeValue"]            = dt.dateTimeValue;
    o["isAtomicClockReferenced"]  = static_cast<int>(dt.isAtomicClockReferenced);
    return o;
}

void dateTimeFromJson(const QJsonObject& o, e57::DateTime& dt)
{
    dt.dateTimeValue           = dbl(o, "dateTimeValue", dt.dateTimeValue);
    dt.isAtomicClockReferenced = static_cast<int32_t>(i64(o, "isAtomicClockReferenced",
                                                          dt.isAtomicClockReferenced));
}

QJsonObject poseToJson(const e57::RigidBodyTransform& p)
{
    QJsonObject rot;
    rot["w"] = p.rotation.w; rot["x"] = p.rotation.x;
    rot["y"] = p.rotation.y; rot["z"] = p.rotation.z;
    QJsonObject tr;
    tr["x"] = p.translation.x; tr["y"] = p.translation.y; tr["z"] = p.translation.z;
    QJsonObject o;
    o["rotation"]    = rot;
    o["translation"] = tr;
    return o;
}

void poseFromJson(const QJsonObject& o, e57::RigidBodyTransform& p)
{
    const QJsonObject rot = o.value("rotation").toObject();
    p.rotation.w = dbl(rot, "w", p.rotation.w);
    p.rotation.x = dbl(rot, "x", p.rotation.x);
    p.rotation.y = dbl(rot, "y", p.rotation.y);
    p.rotation.z = dbl(rot, "z", p.rotation.z);

    const QJsonObject tr = o.value("translation").toObject();
    p.translation.x = dbl(tr, "x", p.translation.x);
    p.translation.y = dbl(tr, "y", p.translation.y);
    p.translation.z = dbl(tr, "z", p.translation.z);
}

QJsonObject cartesianBoundsToJson(const e57::CartesianBounds& b)
{
    QJsonObject o;
    o["xMinimum"] = b.xMinimum; o["xMaximum"] = b.xMaximum;
    o["yMinimum"] = b.yMinimum; o["yMaximum"] = b.yMaximum;
    o["zMinimum"] = b.zMinimum; o["zMaximum"] = b.zMaximum;
    return o;
}

void cartesianBoundsFromJson(const QJsonObject& o, e57::CartesianBounds& b)
{
    b.xMinimum = dbl(o, "xMinimum", b.xMinimum); b.xMaximum = dbl(o, "xMaximum", b.xMaximum);
    b.yMinimum = dbl(o, "yMinimum", b.yMinimum); b.yMaximum = dbl(o, "yMaximum", b.yMaximum);
    b.zMinimum = dbl(o, "zMinimum", b.zMinimum); b.zMaximum = dbl(o, "zMaximum", b.zMaximum);
}

QJsonObject sphericalBoundsToJson(const e57::SphericalBounds& b)
{
    QJsonObject o;
    o["rangeMinimum"]     = b.rangeMinimum;     o["rangeMaximum"]     = b.rangeMaximum;
    o["elevationMinimum"] = b.elevationMinimum; o["elevationMaximum"] = b.elevationMaximum;
    o["azimuthStart"]     = b.azimuthStart;     o["azimuthEnd"]       = b.azimuthEnd;
    return o;
}

void sphericalBoundsFromJson(const QJsonObject& o, e57::SphericalBounds& b)
{
    b.rangeMinimum     = dbl(o, "rangeMinimum",     b.rangeMinimum);
    b.rangeMaximum     = dbl(o, "rangeMaximum",     b.rangeMaximum);
    b.elevationMinimum = dbl(o, "elevationMinimum", b.elevationMinimum);
    b.elevationMaximum = dbl(o, "elevationMaximum", b.elevationMaximum);
    b.azimuthStart     = dbl(o, "azimuthStart",     b.azimuthStart);
    b.azimuthEnd       = dbl(o, "azimuthEnd",       b.azimuthEnd);
}

QJsonObject indexBoundsToJson(const e57::IndexBounds& b)
{
    QJsonObject o;
    o["rowMinimum"]    = i64v(b.rowMinimum);    o["rowMaximum"]    = i64v(b.rowMaximum);
    o["columnMinimum"] = i64v(b.columnMinimum); o["columnMaximum"] = i64v(b.columnMaximum);
    o["returnMinimum"] = i64v(b.returnMinimum); o["returnMaximum"] = i64v(b.returnMaximum);
    return o;
}

void indexBoundsFromJson(const QJsonObject& o, e57::IndexBounds& b)
{
    b.rowMinimum    = i64(o, "rowMinimum",    b.rowMinimum);
    b.rowMaximum    = i64(o, "rowMaximum",    b.rowMaximum);
    b.columnMinimum = i64(o, "columnMinimum", b.columnMinimum);
    b.columnMaximum = i64(o, "columnMaximum", b.columnMaximum);
    b.returnMinimum = i64(o, "returnMinimum", b.returnMinimum);
    b.returnMaximum = i64(o, "returnMaximum", b.returnMaximum);
}

QJsonObject fieldsToJson(const e57::PointStandardizedFieldsAvailable& f)
{
    QJsonObject o;
    o["cartesianXField"]            = f.cartesianXField;
    o["cartesianYField"]            = f.cartesianYField;
    o["cartesianZField"]            = f.cartesianZField;
    o["cartesianInvalidStateField"] = f.cartesianInvalidStateField;

    o["sphericalRangeField"]        = f.sphericalRangeField;
    o["sphericalAzimuthField"]      = f.sphericalAzimuthField;
    o["sphericalElevationField"]    = f.sphericalElevationField;
    o["sphericalInvalidStateField"] = f.sphericalInvalidStateField;

    // The node type and scale of each numeric group decide how the value is
    // physically encoded in the output file (scaled integer vs float vs
    // double). Losing them would not lose a value, but it would silently
    // re-quantise every coordinate on export.
    o["pointRangeMinimum"]  = f.pointRangeMinimum;
    o["pointRangeMaximum"]  = f.pointRangeMaximum;
    o["pointRangeNodeType"] = static_cast<int>(f.pointRangeNodeType);
    o["pointRangeScale"]    = f.pointRangeScale;

    o["angleMinimum"]  = f.angleMinimum;
    o["angleMaximum"]  = f.angleMaximum;
    o["angleNodeType"] = static_cast<int>(f.angleNodeType);
    o["angleScale"]    = f.angleScale;

    o["rowIndexField"]      = f.rowIndexField;
    o["rowIndexMaximum"]    = i64v(f.rowIndexMaximum);
    o["columnIndexField"]   = f.columnIndexField;
    o["columnIndexMaximum"] = i64v(f.columnIndexMaximum);

    o["returnIndexField"] = f.returnIndexField;
    o["returnCountField"] = f.returnCountField;
    o["returnMaximum"]    = static_cast<int>(f.returnMaximum);

    o["timeStampField"]          = f.timeStampField;
    o["isTimeStampInvalidField"] = f.isTimeStampInvalidField;
    o["timeMinimum"]             = f.timeMinimum;
    o["timeMaximum"]             = f.timeMaximum;
    o["timeNodeType"]            = static_cast<int>(f.timeNodeType);
    o["timeScale"]               = f.timeScale;

    o["intensityField"]          = f.intensityField;
    o["isIntensityInvalidField"] = f.isIntensityInvalidField;
    o["intensityNodeType"]       = static_cast<int>(f.intensityNodeType);
    o["intensityScale"]          = f.intensityScale;

    o["colorRedField"]       = f.colorRedField;
    o["colorGreenField"]     = f.colorGreenField;
    o["colorBlueField"]      = f.colorBlueField;
    o["isColorInvalidField"] = f.isColorInvalidField;

    o["normalXField"] = f.normalXField;
    o["normalYField"] = f.normalYField;
    o["normalZField"] = f.normalZField;
    return o;
}

e57::NumericalNodeType nodeType(const QJsonObject& o, const char* k,
                                e57::NumericalNodeType dflt)
{
    const auto v = o.value(QLatin1String(k));
    return v.isDouble() ? static_cast<e57::NumericalNodeType>(v.toInt()) : dflt;
}

void fieldsFromJson(const QJsonObject& o, e57::PointStandardizedFieldsAvailable& f)
{
    f.cartesianXField            = bl(o, "cartesianXField",            f.cartesianXField);
    f.cartesianYField            = bl(o, "cartesianYField",            f.cartesianYField);
    f.cartesianZField            = bl(o, "cartesianZField",            f.cartesianZField);
    f.cartesianInvalidStateField = bl(o, "cartesianInvalidStateField", f.cartesianInvalidStateField);

    f.sphericalRangeField        = bl(o, "sphericalRangeField",        f.sphericalRangeField);
    f.sphericalAzimuthField      = bl(o, "sphericalAzimuthField",      f.sphericalAzimuthField);
    f.sphericalElevationField    = bl(o, "sphericalElevationField",    f.sphericalElevationField);
    f.sphericalInvalidStateField = bl(o, "sphericalInvalidStateField", f.sphericalInvalidStateField);

    f.pointRangeMinimum  = dbl(o, "pointRangeMinimum",  f.pointRangeMinimum);
    f.pointRangeMaximum  = dbl(o, "pointRangeMaximum",  f.pointRangeMaximum);
    f.pointRangeNodeType = nodeType(o, "pointRangeNodeType", f.pointRangeNodeType);
    f.pointRangeScale    = dbl(o, "pointRangeScale",    f.pointRangeScale);

    f.angleMinimum  = dbl(o, "angleMinimum",  f.angleMinimum);
    f.angleMaximum  = dbl(o, "angleMaximum",  f.angleMaximum);
    f.angleNodeType = nodeType(o, "angleNodeType", f.angleNodeType);
    f.angleScale    = dbl(o, "angleScale",    f.angleScale);

    f.rowIndexField      = bl(o, "rowIndexField",    f.rowIndexField);
    f.rowIndexMaximum    = static_cast<uint32_t>(i64(o, "rowIndexMaximum",    f.rowIndexMaximum));
    f.columnIndexField   = bl(o, "columnIndexField", f.columnIndexField);
    f.columnIndexMaximum = static_cast<uint32_t>(i64(o, "columnIndexMaximum", f.columnIndexMaximum));

    f.returnIndexField = bl(o, "returnIndexField", f.returnIndexField);
    f.returnCountField = bl(o, "returnCountField", f.returnCountField);
    f.returnMaximum    = static_cast<uint8_t>(i64(o, "returnMaximum", f.returnMaximum));

    f.timeStampField          = bl(o, "timeStampField",          f.timeStampField);
    f.isTimeStampInvalidField = bl(o, "isTimeStampInvalidField", f.isTimeStampInvalidField);
    f.timeMinimum             = dbl(o, "timeMinimum",            f.timeMinimum);
    f.timeMaximum             = dbl(o, "timeMaximum",            f.timeMaximum);
    f.timeNodeType            = nodeType(o, "timeNodeType",      f.timeNodeType);
    f.timeScale               = dbl(o, "timeScale",              f.timeScale);

    f.intensityField          = bl(o, "intensityField",          f.intensityField);
    f.isIntensityInvalidField = bl(o, "isIntensityInvalidField", f.isIntensityInvalidField);
    f.intensityNodeType       = nodeType(o, "intensityNodeType", f.intensityNodeType);
    f.intensityScale          = dbl(o, "intensityScale",         f.intensityScale);

    f.colorRedField       = bl(o, "colorRedField",       f.colorRedField);
    f.colorGreenField     = bl(o, "colorGreenField",     f.colorGreenField);
    f.colorBlueField      = bl(o, "colorBlueField",      f.colorBlueField);
    f.isColorInvalidField = bl(o, "isColorInvalidField", f.isColorInvalidField);

    f.normalXField = bl(o, "normalXField", f.normalXField);
    f.normalYField = bl(o, "normalYField", f.normalYField);
    f.normalZField = bl(o, "normalZField", f.normalZField);
}

// ── Image2D representations ──────────────────────────────────────────────────
//   The four representation kinds share a jpeg/png/mask/width/height core and
//   differ only in their camera parameters, so the core is factored out.

template <typename Rep>
void repCoreToJson(const Rep& r, QJsonObject& o)
{
    o["jpegImageSize"] = i64v(r.jpegImageSize);
    o["pngImageSize"]  = i64v(r.pngImageSize);
    o["imageMaskSize"] = i64v(r.imageMaskSize);
    o["imageWidth"]    = r.imageWidth;
    o["imageHeight"]   = r.imageHeight;
}

template <typename Rep>
void repCoreFromJson(const QJsonObject& o, Rep& r)
{
    r.jpegImageSize = i64(o, "jpegImageSize", r.jpegImageSize);
    r.pngImageSize  = i64(o, "pngImageSize",  r.pngImageSize);
    r.imageMaskSize = i64(o, "imageMaskSize", r.imageMaskSize);
    r.imageWidth    = static_cast<int32_t>(i64(o, "imageWidth",  r.imageWidth));
    r.imageHeight   = static_cast<int32_t>(i64(o, "imageHeight", r.imageHeight));
}

} // namespace

// ── Data3D ───────────────────────────────────────────────────────────────────

QJsonObject e57Data3DToJson(const e57::Data3D& scan)
{
    QJsonObject o;
    o["name"]        = qs(scan.name);
    o["guid"]        = qs(scan.guid);
    o["description"] = qs(scan.description);

    QJsonArray guids;
    for (const auto& g : scan.originalGuids) guids.append(qs(g));
    if (!guids.isEmpty()) o["originalGuids"] = guids;

    o["sensorVendor"]          = qs(scan.sensorVendor);
    o["sensorModel"]           = qs(scan.sensorModel);
    o["sensorSerialNumber"]    = qs(scan.sensorSerialNumber);
    o["sensorHardwareVersion"] = qs(scan.sensorHardwareVersion);
    o["sensorSoftwareVersion"] = qs(scan.sensorSoftwareVersion);
    o["sensorFirmwareVersion"] = qs(scan.sensorFirmwareVersion);

    o["temperature"]         = static_cast<double>(scan.temperature);
    o["relativeHumidity"]    = static_cast<double>(scan.relativeHumidity);
    o["atmosphericPressure"] = static_cast<double>(scan.atmosphericPressure);

    o["acquisitionStart"] = dateTimeToJson(scan.acquisitionStart);
    o["acquisitionEnd"]   = dateTimeToJson(scan.acquisitionEnd);

    o["pose"]            = poseToJson(scan.pose);
    o["indexBounds"]     = indexBoundsToJson(scan.indexBounds);
    o["cartesianBounds"] = cartesianBoundsToJson(scan.cartesianBounds);
    o["sphericalBounds"] = sphericalBoundsToJson(scan.sphericalBounds);

    QJsonObject il;
    il["intensityMinimum"] = scan.intensityLimits.intensityMinimum;
    il["intensityMaximum"] = scan.intensityLimits.intensityMaximum;
    o["intensityLimits"] = il;

    QJsonObject cl;
    cl["colorRedMinimum"]   = scan.colorLimits.colorRedMinimum;
    cl["colorRedMaximum"]   = scan.colorLimits.colorRedMaximum;
    cl["colorGreenMinimum"] = scan.colorLimits.colorGreenMinimum;
    cl["colorGreenMaximum"] = scan.colorLimits.colorGreenMaximum;
    cl["colorBlueMinimum"]  = scan.colorLimits.colorBlueMinimum;
    cl["colorBlueMaximum"]  = scan.colorLimits.colorBlueMaximum;
    o["colorLimits"] = cl;

    o["pointFields"] = fieldsToJson(scan.pointFields);
    o["pointCount"]  = i64v(static_cast<int64_t>(scan.pointCount));
    return o;
}

void e57Data3DFromJson(const QJsonObject& o, e57::Data3D& scan)
{
    scan.name        = us(o, "name",        scan.name);
    scan.guid        = us(o, "guid",        scan.guid);
    scan.description = us(o, "description", scan.description);

    scan.originalGuids.clear();
    for (const auto& g : o.value("originalGuids").toArray())
        scan.originalGuids.push_back(g.toString().toStdString());

    scan.sensorVendor          = us(o, "sensorVendor",          scan.sensorVendor);
    scan.sensorModel           = us(o, "sensorModel",           scan.sensorModel);
    scan.sensorSerialNumber    = us(o, "sensorSerialNumber",    scan.sensorSerialNumber);
    scan.sensorHardwareVersion = us(o, "sensorHardwareVersion", scan.sensorHardwareVersion);
    scan.sensorSoftwareVersion = us(o, "sensorSoftwareVersion", scan.sensorSoftwareVersion);
    scan.sensorFirmwareVersion = us(o, "sensorFirmwareVersion", scan.sensorFirmwareVersion);

    scan.temperature         = flt(o, "temperature",         scan.temperature);
    scan.relativeHumidity    = flt(o, "relativeHumidity",    scan.relativeHumidity);
    scan.atmosphericPressure = flt(o, "atmosphericPressure", scan.atmosphericPressure);

    dateTimeFromJson(o.value("acquisitionStart").toObject(), scan.acquisitionStart);
    dateTimeFromJson(o.value("acquisitionEnd").toObject(),   scan.acquisitionEnd);

    poseFromJson(o.value("pose").toObject(),                       scan.pose);
    indexBoundsFromJson(o.value("indexBounds").toObject(),         scan.indexBounds);
    cartesianBoundsFromJson(o.value("cartesianBounds").toObject(), scan.cartesianBounds);
    sphericalBoundsFromJson(o.value("sphericalBounds").toObject(), scan.sphericalBounds);

    const QJsonObject il = o.value("intensityLimits").toObject();
    scan.intensityLimits.intensityMinimum = dbl(il, "intensityMinimum",
                                                scan.intensityLimits.intensityMinimum);
    scan.intensityLimits.intensityMaximum = dbl(il, "intensityMaximum",
                                                scan.intensityLimits.intensityMaximum);

    const QJsonObject cl = o.value("colorLimits").toObject();
    scan.colorLimits.colorRedMinimum   = dbl(cl, "colorRedMinimum",   scan.colorLimits.colorRedMinimum);
    scan.colorLimits.colorRedMaximum   = dbl(cl, "colorRedMaximum",   scan.colorLimits.colorRedMaximum);
    scan.colorLimits.colorGreenMinimum = dbl(cl, "colorGreenMinimum", scan.colorLimits.colorGreenMinimum);
    scan.colorLimits.colorGreenMaximum = dbl(cl, "colorGreenMaximum", scan.colorLimits.colorGreenMaximum);
    scan.colorLimits.colorBlueMinimum  = dbl(cl, "colorBlueMinimum",  scan.colorLimits.colorBlueMinimum);
    scan.colorLimits.colorBlueMaximum  = dbl(cl, "colorBlueMaximum",  scan.colorLimits.colorBlueMaximum);

    fieldsFromJson(o.value("pointFields").toObject(), scan.pointFields);
    scan.pointCount = static_cast<size_t>(i64(o, "pointCount", static_cast<int64_t>(scan.pointCount)));
}

// ── Image2D ──────────────────────────────────────────────────────────────────

QJsonObject e57Image2DToJson(const e57::Image2D& img)
{
    QJsonObject o;
    o["name"]        = qs(img.name);
    o["guid"]        = qs(img.guid);
    o["description"] = qs(img.description);

    o["acquisitionDateTime"]  = dateTimeToJson(img.acquisitionDateTime);
    o["associatedData3DGuid"] = qs(img.associatedData3DGuid);

    o["sensorVendor"]       = qs(img.sensorVendor);
    o["sensorModel"]        = qs(img.sensorModel);
    o["sensorSerialNumber"] = qs(img.sensorSerialNumber);

    o["pose"] = poseToJson(img.pose);

    QJsonObject vis; repCoreToJson(img.visualReferenceRepresentation, vis);
    o["visualReferenceRepresentation"] = vis;

    QJsonObject pin; repCoreToJson(img.pinholeRepresentation, pin);
    pin["focalLength"]      = img.pinholeRepresentation.focalLength;
    pin["pixelWidth"]       = img.pinholeRepresentation.pixelWidth;
    pin["pixelHeight"]      = img.pinholeRepresentation.pixelHeight;
    pin["principalPointX"]  = img.pinholeRepresentation.principalPointX;
    pin["principalPointY"]  = img.pinholeRepresentation.principalPointY;
    o["pinholeRepresentation"] = pin;

    QJsonObject sph; repCoreToJson(img.sphericalRepresentation, sph);
    sph["pixelWidth"]  = img.sphericalRepresentation.pixelWidth;
    sph["pixelHeight"] = img.sphericalRepresentation.pixelHeight;
    o["sphericalRepresentation"] = sph;

    QJsonObject cyl; repCoreToJson(img.cylindricalRepresentation, cyl);
    cyl["pixelWidth"]      = img.cylindricalRepresentation.pixelWidth;
    cyl["pixelHeight"]     = img.cylindricalRepresentation.pixelHeight;
    cyl["radius"]          = img.cylindricalRepresentation.radius;
    cyl["principalPointY"] = img.cylindricalRepresentation.principalPointY;
    o["cylindricalRepresentation"] = cyl;

    return o;
}

void e57Image2DFromJson(const QJsonObject& o, e57::Image2D& img)
{
    img.name        = us(o, "name",        img.name);
    img.guid        = us(o, "guid",        img.guid);
    img.description = us(o, "description", img.description);

    dateTimeFromJson(o.value("acquisitionDateTime").toObject(), img.acquisitionDateTime);
    img.associatedData3DGuid = us(o, "associatedData3DGuid", img.associatedData3DGuid);

    img.sensorVendor       = us(o, "sensorVendor",       img.sensorVendor);
    img.sensorModel        = us(o, "sensorModel",        img.sensorModel);
    img.sensorSerialNumber = us(o, "sensorSerialNumber", img.sensorSerialNumber);

    poseFromJson(o.value("pose").toObject(), img.pose);

    repCoreFromJson(o.value("visualReferenceRepresentation").toObject(),
                    img.visualReferenceRepresentation);

    const QJsonObject pin = o.value("pinholeRepresentation").toObject();
    repCoreFromJson(pin, img.pinholeRepresentation);
    img.pinholeRepresentation.focalLength     = dbl(pin, "focalLength",     img.pinholeRepresentation.focalLength);
    img.pinholeRepresentation.pixelWidth      = dbl(pin, "pixelWidth",      img.pinholeRepresentation.pixelWidth);
    img.pinholeRepresentation.pixelHeight     = dbl(pin, "pixelHeight",     img.pinholeRepresentation.pixelHeight);
    img.pinholeRepresentation.principalPointX = dbl(pin, "principalPointX", img.pinholeRepresentation.principalPointX);
    img.pinholeRepresentation.principalPointY = dbl(pin, "principalPointY", img.pinholeRepresentation.principalPointY);

    const QJsonObject sph = o.value("sphericalRepresentation").toObject();
    repCoreFromJson(sph, img.sphericalRepresentation);
    img.sphericalRepresentation.pixelWidth  = dbl(sph, "pixelWidth",  img.sphericalRepresentation.pixelWidth);
    img.sphericalRepresentation.pixelHeight = dbl(sph, "pixelHeight", img.sphericalRepresentation.pixelHeight);

    const QJsonObject cyl = o.value("cylindricalRepresentation").toObject();
    repCoreFromJson(cyl, img.cylindricalRepresentation);
    img.cylindricalRepresentation.pixelWidth      = dbl(cyl, "pixelWidth",      img.cylindricalRepresentation.pixelWidth);
    img.cylindricalRepresentation.pixelHeight     = dbl(cyl, "pixelHeight",     img.cylindricalRepresentation.pixelHeight);
    img.cylindricalRepresentation.radius          = dbl(cyl, "radius",          img.cylindricalRepresentation.radius);
    img.cylindricalRepresentation.principalPointY = dbl(cyl, "principalPointY", img.cylindricalRepresentation.principalPointY);
}

#endif // HAVE_E57
