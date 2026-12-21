#include "SourceExport.h"
#include "CloudWriter.h"
#include "CloudWriterDetail.h"
#include "PointMask.h"
#include "RigidTransform.h"
#include <QDate>
#include <QDebug>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSet>
#include <QTemporaryDir>
#include <QUuid>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <memory>

#ifdef HAVE_E57
#  include <E57SimpleWriter.h>
#endif

using namespace cwd;

namespace {

// ── The source list ──────────────────────────────────────────────────────────
QJsonObject sourceJson(const OocCloud& cloud, int id)
{
    if (id < 0) return {};
    const QJsonArray arr = QJsonDocument::fromJson(cloud.blob(OocBlobTag::SourceList)).object()
                               .value("sources").toArray();
    for (const auto& v : arr) {
        const QJsonObject o = v.toObject();
        if (o.value("id").toInt(-1) == id) return o;
    }
    return id < arr.size() ? arr[id].toObject() : QJsonObject{};
}

// One point, in the output frame, with the fields LAS and E57 share.
struct GenPoint {
    double   x = 0, y = 0, z = 0;
    uint16_t intensity = 0;
    uint8_t  ret = 1, nret = 1;
    uint8_t  classification = 0;
    uint8_t  classFlags = 0;      // PDRF 6 bits: synthetic, key-point, withheld, overlap
    uint8_t  scanBits = 0;        // PDRF 6 byte 15 bits 4-7: channel, direction, edge
    uint8_t  userData = 0;
    int16_t  scanAngle = 0;       // 0.006° units
    uint16_t pointSourceId = 0;
    double   time = 0;
    uint16_t r = 0, g = 0, b = 0;
};

// ── Record decoders ──────────────────────────────────────────────────────────
//   A source's own records, decoded into GenPoint in the output frame (the
//   world coordinates the cloud stores, moved by `T` when the source is
//   written in other coordinates).
class Decoder {
public:
    virtual ~Decoder() = default;
    // false: the point has no coordinates (an invalid E57 return).
    virtual bool decode(const uint8_t* rec, GenPoint& p) const = 0;
    bool hasColor = false, hasTime = false, hasIntensity = false, hasReturns = false;
    bool isLas = false;
    double lasScale[3] = {0.001, 0.001, 0.001};
    double lasOffset[3] = {0, 0, 0};
    bool moved() const { return moved_; }

protected:
    bool   moved_ = false;
    double T_[16] = {};
    void place(const double w[3], GenPoint& p) const {
        if (!moved_) { p.x = w[0]; p.y = w[1]; p.z = w[2]; return; }
        double o[3];
        applyRigid(T_, w, o);
        p.x = o[0]; p.y = o[1]; p.z = o[2];
    }
    friend std::unique_ptr<Decoder> makeDecoder(const OocCloud&, int, const double*, QString*);
};

class LasDecoder final : public Decoder {
public:
    uint32_t fmt = 0;
    double   scale[3] = {1, 1, 1}, off[3] = {0, 0, 0};
    bool decode(const uint8_t* rec, GenPoint& p) const override {
        int32_t q[3];
        std::memcpy(q, rec, 12);
        const double w[3] = { q[0] * scale[0] + off[0], q[1] * scale[1] + off[1], q[2] * scale[2] + off[2] };
        place(w, p);
        std::memcpy(&p.intensity, rec + 12, 2);
        const uint8_t b14 = rec[14], b15 = rec[15];
        if (fmt <= 5) {
            p.ret = b14 & 7; p.nret = (b14 >> 3) & 7;
            p.scanBits = static_cast<uint8_t>(((b14 >> 6) & 1) << 6 | ((b14 >> 7) & 1) << 7);
            p.classification = b15 & 31;
            p.classFlags = b15 >> 5;
            p.scanAngle = static_cast<int16_t>(std::lround(static_cast<int8_t>(rec[16]) / 0.006));
            p.userData = rec[17];
            std::memcpy(&p.pointSourceId, rec + 18, 2);
            if (fmt == 1 || fmt == 3 || fmt == 4 || fmt == 5) std::memcpy(&p.time, rec + 20, 8);
            const int rgbAt = fmt == 2 ? 20 : (fmt == 3 || fmt == 5) ? 28 : -1;
            if (rgbAt > 0) { std::memcpy(&p.r, rec + rgbAt, 2); std::memcpy(&p.g, rec + rgbAt + 2, 2); std::memcpy(&p.b, rec + rgbAt + 4, 2); }
        } else {
            p.ret = b14 & 15; p.nret = b14 >> 4;
            p.classFlags = b15 & 15;
            p.scanBits = b15 & 0xF0;
            p.classification = rec[16];
            p.userData = rec[17];
            std::memcpy(&p.scanAngle, rec + 18, 2);
            std::memcpy(&p.pointSourceId, rec + 20, 2);
            std::memcpy(&p.time, rec + 22, 8);
            if (fmt == 7 || fmt == 8 || fmt == 10) { std::memcpy(&p.r, rec + 30, 2); std::memcpy(&p.g, rec + 32, 2); std::memcpy(&p.b, rec + 34, 2); }
        }
        return true;
    }
};

class E57Decoder final : public Decoder {
public:
    struct Scan { double R[9]; double t[3]; double iMin = 0, iMax = 0; double cMax = 255; };
    std::vector<Scan> scans;
    int offCart = -1, offSph = -1, offInt = -1, offCol = -1, offScan = -1, offRet = -1, offTime = -1, offFlags = -1;
    bool decode(const uint8_t* rec, GenPoint& p) const override {
        uint16_t si = 0;
        if (offScan >= 0) std::memcpy(&si, rec + offScan, 2);
        const Scan& s = scans[si < scans.size() ? si : 0];
        double l[3];
        const bool cartBad = offFlags >= 0 && rec[offFlags] == 2;
        if (offCart >= 0 && !cartBad) {
            std::memcpy(l, rec + offCart, 24);
        } else if (offSph >= 0 && !(offFlags >= 0 && rec[offFlags + 1] == 2)) {
            double rae[3];
            std::memcpy(rae, rec + offSph, 24);
            l[0] = rae[0] * std::cos(rae[2]) * std::cos(rae[1]);
            l[1] = rae[0] * std::cos(rae[2]) * std::sin(rae[1]);
            l[2] = rae[0] * std::sin(rae[2]);
        } else {
            return false;
        }
        const double w[3] = { s.R[0] * l[0] + s.R[1] * l[1] + s.R[2] * l[2] + s.t[0],
                              s.R[3] * l[0] + s.R[4] * l[1] + s.R[5] * l[2] + s.t[1],
                              s.R[6] * l[0] + s.R[7] * l[1] + s.R[8] * l[2] + s.t[2] };
        place(w, p);
        if (offInt >= 0) {
            double v;
            std::memcpy(&v, rec + offInt, 8);
            double u = s.iMax > s.iMin ? (v - s.iMin) / (s.iMax - s.iMin) : (v <= 1.0 ? v : v / 65535.0);
            p.intensity = static_cast<uint16_t>(std::lround(std::clamp(u, 0.0, 1.0) * 65535.0));
        }
        if (offCol >= 0) {
            uint16_t c[3];
            std::memcpy(c, rec + offCol, 6);
            const double k = s.cMax <= 255.0 ? 257.0 : 1.0;
            p.r = static_cast<uint16_t>(std::min(65535.0, c[0] * k));
            p.g = static_cast<uint16_t>(std::min(65535.0, c[1] * k));
            p.b = static_cast<uint16_t>(std::min(65535.0, c[2] * k));
        }
        if (offRet >= 0) {
            const int idx = static_cast<int8_t>(rec[offRet]), cnt = static_cast<int8_t>(rec[offRet + 1]);
            p.nret = static_cast<uint8_t>(std::clamp(cnt, 1, 15));
            p.ret  = static_cast<uint8_t>(std::clamp(idx + 1, 1, 15));
        }
        if (offTime >= 0) std::memcpy(&p.time, rec + offTime, 8);
        p.pointSourceId = si;
        return true;
    }
};

std::unique_ptr<Decoder> makeDecoder(const OocCloud& cloud, int id, const double* T, QString* error)
{
    const ExportSource src = exportSource(cloud, id);
    std::unique_ptr<Decoder> d;
    if (src.schema == OocAttrSchema::RawLas) {
        const QByteArray h = src.blob(OocBlobTag::LasHeader);
        if (h.size() < 227) { if (error) *error = QObject::tr("%1: no archived LAS header").arg(SourceExport::sourceName(cloud, id)); return nullptr; }
        auto l = std::make_unique<LasDecoder>();
        l->fmt = src.lasFmt & 0x3F;
        for (int k = 0; k < 3; ++k) {
            l->scale[k] = peek<double>(h, LasOff::ScaleX + 8 * k, 1.0);
            l->off[k]   = peek<double>(h, LasOff::OffsetX + 8 * k, 0.0);
            l->lasScale[k] = l->scale[k];
            l->lasOffset[k] = l->off[k];
        }
        l->isLas = true;
        l->hasIntensity = l->hasReturns = true;
        l->hasColor = l->fmt == 2 || l->fmt == 3 || l->fmt == 5 || l->fmt == 7 || l->fmt == 8 || l->fmt == 10;
        l->hasTime  = l->fmt == 1 || l->fmt >= 3;
        d = std::move(l);
    } else if (src.schema == OocAttrSchema::CanonicalE57) {
        auto e = std::make_unique<E57Decoder>();
        const uint32_t m = src.canonMask;
        e->offCart = oocE57FieldOffset(m, E57F_Cartesian);
        e->offSph  = oocE57FieldOffset(m, E57F_Spherical);
        e->offInt  = oocE57FieldOffset(m, E57F_Intensity);
        e->offCol  = oocE57FieldOffset(m, E57F_ColorRgb16);
        e->offScan = oocE57FieldOffset(m, E57F_ScanIndex);
        e->offRet  = oocE57FieldOffset(m, E57F_Returns);
        e->offTime = oocE57FieldOffset(m, E57F_TimeStamp);
        e->offFlags = oocE57FieldOffset(m, E57F_InvalidFlags);
        if (e->offCart < 0 && e->offSph < 0) {
            if (error) *error = QObject::tr("%1: no stored coordinates").arg(SourceExport::sourceName(cloud, id));
            return nullptr;
        }
        const QJsonArray scans = QJsonDocument::fromJson(src.blob(OocBlobTag::E57Scans)).object().value("scans").toArray();
        for (const auto& v : scans) {
            const QJsonObject o = v.toObject();
            const QJsonObject pose = o.value("pose").toObject();
            const QJsonObject r = pose.value("rotation").toObject(), t = pose.value("translation").toObject();
            const double w = r.value("w").toDouble(1), x = r.value("x").toDouble(), y = r.value("y").toDouble(), z = r.value("z").toDouble();
            E57Decoder::Scan s;
            const double R[9] = {1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
                                 2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
                                 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)};
            std::copy(R, R + 9, s.R);
            s.t[0] = t.value("x").toDouble(); s.t[1] = t.value("y").toDouble(); s.t[2] = t.value("z").toDouble();
            const QJsonObject il = o.value("intensityLimits").toObject();
            s.iMin = il.value("intensityMinimum").toDouble(); s.iMax = il.value("intensityMaximum").toDouble();
            s.cMax = o.value("colorLimits").toObject().value("colorRedMaximum").toDouble(255);
            e->scans.push_back(s);
        }
        if (e->scans.empty()) e->scans.push_back(E57Decoder::Scan{{1, 0, 0, 0, 1, 0, 0, 0, 1}, {0, 0, 0}});
        e->hasColor = e->offCol >= 0;
        e->hasTime = e->offTime >= 0;
        e->hasIntensity = e->offInt >= 0;
        e->hasReturns = e->offRet >= 0;
        d = std::move(e);
    } else {
        if (error) *error = QObject::tr("%1 stores no per-point records (imported geometry-only)")
                                .arg(SourceExport::sourceName(cloud, id));
        return nullptr;
    }
    if (T) { d->moved_ = true; std::copy(T, T + 16, d->T_); }
    return d;
}

// ── A part of an export: one source and how it is placed ─────────────────────
struct Part {
    int     id = -1;
    bool    moved = false;
    double  T[16] = {1, 0, 0, 0,  0, 1, 0, 0,  0, 0, 1, 0,  0, 0, 0, 1};
    QString crs;                 // coordinate system of the part in the output frame
    bool    crsKnown = true;
    const PointRule* rule = nullptr;   // what the mask adds; null: nothing
};

// World box of a source in the output frame (conservative when moved).
void partBox(const OocCloud& cloud, const Part& p, double lo[3], double hi[3])
{
    double bmin[3], bmax[3];
    const OocSourceDesc* d = cloud.source(p.id);
    if (d && (d->bboxMax[0] > d->bboxMin[0] || d->bboxMax[1] > d->bboxMin[1])) {
        for (int k = 0; k < 3; ++k) { bmin[k] = d->bboxMin[k]; bmax[k] = d->bboxMax[k]; }
    } else {
        for (int k = 0; k < 3; ++k) {
            bmin[k] = cloud.globalBmin()[k] + cloud.origin()[k];
            bmax[k] = cloud.globalBmax()[k] + cloud.origin()[k];
        }
    }
    if (!p.moved) {
        for (int k = 0; k < 3; ++k) { lo[k] = bmin[k]; hi[k] = bmax[k]; }
        return;
    }
    for (int k = 0; k < 3; ++k) { lo[k] = 1e300; hi[k] = -1e300; }
    for (int c = 0; c < 8; ++c) {
        const double v[3] = { c & 1 ? bmax[0] : bmin[0], c & 2 ? bmax[1] : bmin[1], c & 4 ? bmax[2] : bmin[2] };
        double o[3];
        applyRigid(p.T, v, o);
        for (int k = 0; k < 3; ++k) { lo[k] = std::min(lo[k], o[k]); hi[k] = std::max(hi[k], o[k]); }
    }
}

uint64_t partPoints(const OocCloud& cloud, int id)
{
    const OocSourceDesc* d = cloud.source(id);
    return d ? d->pointCount : cloud.totalPoints();
}

// ── Generic LAS: LAS 1.4, point format 6 / 7 ─────────────────────────────────
//   For sources written into another file than their own: a conversion, or
//   several sources in one file. The scale is the finest of the LAS sources'
//   (1/10 mm when there are none), coarsened only if the extent needs it; the
//   offset is the box centre, rounded.
bool writeGenericLas(const OocCloud& cloud, const std::vector<Part>& parts, const QString& outPath,
                     const QString& crs, const std::function<void(int)>& progress, QString* error)
{
    std::vector<std::unique_ptr<Decoder>> dec;
    bool color = false;
    double scale = 1e300;
    double lo[3] = {1e300, 1e300, 1e300}, hi[3] = {-1e300, -1e300, -1e300};
    uint64_t total = 0;
    for (const Part& p : parts) {
        dec.push_back(makeDecoder(cloud, p.id, p.moved ? p.T : nullptr, error));
        if (!dec.back()) return false;
        color |= dec.back()->hasColor;
        if (dec.back()->isLas) scale = std::min({scale, dec.back()->lasScale[0], dec.back()->lasScale[1], dec.back()->lasScale[2]});
        double a[3], b[3];
        partBox(cloud, p, a, b);
        for (int k = 0; k < 3; ++k) { lo[k] = std::min(lo[k], a[k]); hi[k] = std::max(hi[k], b[k]); }
        total += partPoints(cloud, p.id);
    }
    if (scale > 1e299) scale = 0.0001;
    double off[3], half = 0;
    for (int k = 0; k < 3; ++k) {
        off[k] = std::round((lo[k] + hi[k]) / 2);
        half = std::max(half, std::max(hi[k] - off[k], off[k] - lo[k]));
    }
    // Room for points a little outside the recorded box (moved boxes are
    // conservative, but recorded ones are float): 2 % and 1 m.
    half = half * 1.02 + 1.0;
    while (half / scale > 2.0e9) scale *= 10;

    const uint8_t  pdrf = color ? 7 : 6;
    const uint16_t recLen = color ? 36 : 30;
    const QByteArray vlr = crs.isEmpty() ? QByteArray() : wktVlr(crs);

    QByteArray hdr(375, '\0');
    std::memcpy(hdr.data(), "LASF", 4);
    poke<uint16_t>(hdr, LasOff::GlobalEncoding, 0x10);   // WKT: required for point formats 6-10
    {
        const QByteArray g = QUuid::createUuid().toRfc4122();
        std::memcpy(hdr.data() + 8, g.constData(), 16);
    }
    hdr[24] = 1; hdr[25] = 4;
    {
        // Both fields are char[32], NUL-padded (the header starts zeroed).
        static constexpr char kSystemId[] = "PointSilva source export";
        static constexpr char kSoftware[] = "PointSilva Core";
        static_assert(sizeof(kSystemId) - 1 <= 32 && sizeof(kSoftware) - 1 <= 32);
        std::memcpy(hdr.data() + LasOff::SystemId, kSystemId, sizeof(kSystemId) - 1);
        std::memcpy(hdr.data() + LasOff::Software, kSoftware, sizeof(kSoftware) - 1);
    }
    poke<uint16_t>(hdr, LasOff::CreationDay, static_cast<uint16_t>(QDate::currentDate().dayOfYear()));
    poke<uint16_t>(hdr, LasOff::CreationYear, static_cast<uint16_t>(QDate::currentDate().year()));
    poke<uint16_t>(hdr, LasOff::HeaderSize, 375);
    poke<uint32_t>(hdr, LasOff::OffsetToPoints, static_cast<uint32_t>(375 + vlr.size()));
    poke<uint32_t>(hdr, LasOff::NumVlrs, vlr.isEmpty() ? 0u : 1u);
    poke<uint8_t>(hdr, LasOff::PointFormatId, pdrf);
    poke<uint16_t>(hdr, LasOff::PointRecordLen, recLen);
    for (int k = 0; k < 3; ++k) {
        poke<double>(hdr, LasOff::ScaleX + 8 * k, scale);
        poke<double>(hdr, LasOff::OffsetX + 8 * k, off[k]);
    }

    std::ofstream f(outPath.toStdString(), std::ios::binary | std::ios::trunc);
    if (!f) { if (error) *error = QObject::tr("Cannot create %1").arg(outPath); return false; }
    f.write(hdr.constData(), hdr.size());
    if (!vlr.isEmpty()) f.write(vlr.constData(), vlr.size());

    uint64_t written = 0, skipped = 0, byRet[16] = {};
    double bmin[3] = {1e300, 1e300, 1e300}, bmax[3] = {-1e300, -1e300, -1e300};
    bool range = false;
    std::vector<char> buf;
    buf.reserve(size_t{1} << 22);
    uint64_t seen = 0;
    int lastPct = -1;
    for (size_t pi = 0; pi < parts.size(); ++pi) {
        const ExportSource src = exportSource(cloud, parts[pi].id);
        const Decoder& d = *dec[pi];
        const bool ok = forEachSourceRecord(src, [&](const uint8_t* rec) -> bool {
            ++seen;
            PointRule::Decision dec;
            if (parts[pi].rule) {
                dec = parts[pi].rule->decide(src.pos.node, src.pos.index);
                if (!dec.keep) return true;
            }
            GenPoint p;
            if (!d.decode(rec, p)) { ++skipped; return true; }
            if (dec.cls >= 0) p.classification = static_cast<uint8_t>(dec.cls);
            char r[36] = {};
            const double w[3] = {p.x, p.y, p.z};
            for (int k = 0; k < 3; ++k) {
                const double v = std::round((w[k] - off[k]) / scale);
                if (!(v >= -2147483648.0 && v <= 2147483647.0)) { range = true; return false; }
                const int32_t q = static_cast<int32_t>(v);
                std::memcpy(r + 4 * k, &q, 4);
                const double back = q * scale + off[k];
                bmin[k] = std::min(bmin[k], back); bmax[k] = std::max(bmax[k], back);
            }
            std::memcpy(r + 12, &p.intensity, 2);
            const uint8_t ret = std::clamp<uint8_t>(p.ret, 0, 15), nret = std::clamp<uint8_t>(p.nret, 0, 15);
            r[14] = static_cast<char>(ret | (nret << 4));
            r[15] = static_cast<char>((p.classFlags & 15) | (p.scanBits & 0xF0));
            r[16] = static_cast<char>(p.classification);
            r[17] = static_cast<char>(p.userData);
            std::memcpy(r + 18, &p.scanAngle, 2);
            std::memcpy(r + 20, &p.pointSourceId, 2);
            std::memcpy(r + 22, &p.time, 8);
            if (color) { std::memcpy(r + 30, &p.r, 2); std::memcpy(r + 32, &p.g, 2); std::memcpy(r + 34, &p.b, 2); }
            buf.insert(buf.end(), r, r + recLen);
            if (buf.size() >= (size_t{1} << 22)) { f.write(buf.data(), static_cast<std::streamsize>(buf.size())); buf.clear(); }
            if (ret >= 1) ++byRet[ret];
            ++written;
            if (progress && total) {
                const int pct = static_cast<int>(seen * 100 / total);
                if (pct != lastPct && seen % 65536 == 0) { progress(std::min(pct, 99)); lastPct = pct; }
            }
            return static_cast<bool>(f);
        }, {});
        if (range) {
            if (error) *error = QObject::tr("A point lies outside the range the LAS scale allows; export to E57 instead");
            return false;
        }
        if (!ok) { if (error) *error = QObject::tr("Failed while writing %1").arg(outPath); return false; }
    }
    if (!buf.empty()) f.write(buf.data(), static_cast<std::streamsize>(buf.size()));

    poke<uint64_t>(hdr, LasOff::PtCount14, written);
    for (int r = 0; r < 15; ++r) poke<uint64_t>(hdr, LasOff::PtByRet14 + 8 * r, byRet[r + 1]);
    if (written) {
        const double box[6] = { bmax[0], bmin[0], bmax[1], bmin[1], bmax[2], bmin[2] };
        for (int k = 0; k < 6; ++k) poke<double>(hdr, LasOff::MaxX + 8 * k, box[k]);
    }
    f.seekp(0);
    f.write(hdr.constData(), hdr.size());
    f.close();
    if (!f) { if (error) *error = QObject::tr("I/O error writing %1").arg(outPath); return false; }
    if (skipped) qWarning() << "SourceExport:" << skipped << "points without coordinates were not written";
    return true;
}

#ifdef HAVE_E57
// ── Generic E57: E57 sources' scans, one scan per LAS source ─────────────────
bool writeLasScan(e57::Writer& writer, const OocCloud& cloud, const Part& part, const Decoder& d,
                  const std::function<void(int)>& progress, uint64_t base, uint64_t total, QString* error)
{
    const ExportSource src = exportSource(cloud, part.id);
    double lo[3], hi[3];
    partBox(cloud, part, lo, hi);
    double c[3], half = 0;
    for (int k = 0; k < 3; ++k) { c[k] = std::round((lo[k] + hi[k]) / 2); half = std::max({half, hi[k] - c[k], c[k] - lo[k]}); }
    half = half * 1.02 + 1.0;
    double scale = std::min({d.lasScale[0], d.lasScale[1], d.lasScale[2]});
    while (half / scale > 2.0e9) scale *= 10;
    // Unmoved, with one scale: the scan's origin on the LAS grid, so the E57
    // integers are the LAS integers shifted — no requantisation at all.
    if (!d.moved() && d.lasScale[0] == scale && d.lasScale[1] == scale && d.lasScale[2] == scale)
        for (int k = 0; k < 3; ++k) c[k] = d.lasOffset[k] + std::round((c[k] - d.lasOffset[k]) / scale) * scale;

    e57::Data3D hdr;
    hdr.name = SourceExport::sourceName(cloud, part.id).toStdString();
    hdr.guid = QUuid::createUuid().toString().toStdString();
    hdr.description = "Exported from a PointSilva cloud";
    hdr.pose.translation.x = c[0]; hdr.pose.translation.y = c[1]; hdr.pose.translation.z = c[2];
    const PointRule* rule = part.rule && part.rule->filters() ? part.rule : nullptr;
    uint64_t kept = src.nPoints;
    if (rule) {   // the header declares the count: hidden points left out are counted first
        kept = 0;
        forEachSourceRecord(src, [&](const uint8_t*) -> bool {
            if (rule->decide(src.pos.node, src.pos.index).keep) ++kept;
            return true;
        }, {});
    }
    hdr.pointCount = static_cast<int64_t>(kept);
    auto& pf = hdr.pointFields;
    pf.cartesianXField = pf.cartesianYField = pf.cartesianZField = true;
    pf.pointRangeNodeType = e57::NumericalNodeType::ScaledInteger;
    pf.pointRangeScale = scale;
    pf.pointRangeMinimum = -half; pf.pointRangeMaximum = half;
    pf.intensityField = true;
    pf.intensityNodeType = e57::NumericalNodeType::Integer;
    hdr.intensityLimits.intensityMinimum = 0; hdr.intensityLimits.intensityMaximum = 65535;
    if (d.hasColor) {
        pf.colorRedField = pf.colorGreenField = pf.colorBlueField = true;
        hdr.colorLimits.colorRedMinimum = hdr.colorLimits.colorGreenMinimum = hdr.colorLimits.colorBlueMinimum = 0;
        hdr.colorLimits.colorRedMaximum = hdr.colorLimits.colorGreenMaximum = hdr.colorLimits.colorBlueMaximum = 65535;
    }
    pf.returnIndexField = pf.returnCountField = true;
    pf.returnMaximum = 15;
    if (d.hasTime) { pf.timeStampField = true; pf.timeNodeType = e57::NumericalNodeType::Double; }
    hdr.cartesianBounds.xMinimum = lo[0] - c[0]; hdr.cartesianBounds.xMaximum = hi[0] - c[0];
    hdr.cartesianBounds.yMinimum = lo[1] - c[1]; hdr.cartesianBounds.yMaximum = hi[1] - c[1];
    hdr.cartesianBounds.zMinimum = lo[2] - c[2]; hdr.cartesianBounds.zMaximum = hi[2] - c[2];

    constexpr size_t CHUNK = 65536;
    std::vector<double> bx(CHUNK), by(CHUNK), bz(CHUNK), bi(CHUNK), bt(CHUNK);
    std::vector<uint16_t> br(CHUNK), bg(CHUNK), bb(CHUNK);
    std::vector<int8_t> ri(CHUNK), rc(CHUNK);
    e57::Data3DPointsDouble pd{};
    pd.cartesianX = bx.data(); pd.cartesianY = by.data(); pd.cartesianZ = bz.data();
    pd.intensity = bi.data();
    if (d.hasColor) { pd.colorRed = br.data(); pd.colorGreen = bg.data(); pd.colorBlue = bb.data(); }
    pd.returnIndex = ri.data(); pd.returnCount = rc.data();
    if (d.hasTime) pd.timeStamp = bt.data();

    const int64_t di = writer.NewData3D(hdr);
    auto cvw = writer.SetUpData3DPointsData(di, CHUNK, pd);
    size_t n = 0;
    uint64_t seen = 0;
    const bool ok = forEachSourceRecord(src, [&](const uint8_t* rec) -> bool {
        if (rule && !rule->decide(src.pos.node, src.pos.index).keep) return true;
        GenPoint p;
        d.decode(rec, p);
        bx[n] = p.x - c[0]; by[n] = p.y - c[1]; bz[n] = p.z - c[2];
        bi[n] = p.intensity;
        br[n] = p.r; bg[n] = p.g; bb[n] = p.b;
        ri[n] = static_cast<int8_t>(std::max(0, p.ret - 1));
        rc[n] = static_cast<int8_t>(std::max<int>(1, p.nret));
        bt[n] = p.time;
        if (++n == CHUNK) { cvw.write(n); n = 0; }
        if (progress && total && (++seen % 65536) == 0) progress(static_cast<int>((base + seen) * 100 / total));
        return true;
    }, {});
    if (n) cvw.write(n);
    cvw.close();
    if (!ok && error) *error = QObject::tr("Failed while reading %1").arg(SourceExport::sourceName(cloud, part.id));
    return ok;
}

bool writeGenericE57(const OocCloud& cloud, const std::vector<Part>& parts, const QString& outPath,
                     const QString& crs, bool preserveOrder, const std::function<void(int)>& progress,
                     QString* error)
{
    uint64_t total = 0;
    for (const Part& p : parts) total += partPoints(cloud, p.id);
    try {
        e57::WriterOptions wo;
        wo.guid = QUuid::createUuid().toString().toStdString();
        wo.coordinateMetadata = crs.toStdString();
        e57::Writer writer(outPath.toStdString(), wo);
        if (!writer.IsOpen()) { if (error) *error = QObject::tr("Cannot create %1").arg(outPath); return false; }
        uint64_t base = 0;
        for (const Part& p : parts) {
            const ExportSource src = exportSource(cloud, p.id);
            const uint64_t n = partPoints(cloud, p.id);
            const int lo = total ? static_cast<int>(base * 100 / total) : 0;
            const int hi = total ? static_cast<int>((base + n) * 100 / total) : 100;
            if (src.schema == OocAttrSchema::CanonicalE57) {
                ExportOptions o;
                o.sourceId = p.id;
                o.preserveOrder = preserveOrder;
                o.hasTransform = p.moved;
                std::copy(p.T, p.T + 16, o.transform);
                o.rule = p.rule;
                o.tempDir = QFileInfo(outPath).absolutePath();
                o.progress = progress;
                if (!writeE57Scans(writer, src, o, lo, hi, error)) return false;
                writeE57Images(writer, src, o);
            } else {
                QString e;
                auto d = makeDecoder(cloud, p.id, p.moved ? p.T : nullptr, &e);
                if (!d) { if (error) *error = e; return false; }
                if (!writeLasScan(writer, cloud, p, *d, progress, base, total, error)) return false;
            }
            base += n;
        }
        writer.Close();
        return true;
    } catch (const e57::E57Exception& ex) {
        if (error) *error = QObject::tr("E57 export failed: %1").arg(ex.what());
    } catch (const std::exception& ex) {
        if (error) *error = QObject::tr("E57 export failed: %1").arg(ex.what());
    }
    return false;
}
#endif

QString extensionOf(SourceExportJob::Format f)
{
    switch (f) {
    case SourceExportJob::Format::Las: return "las";
    case SourceExportJob::Format::Laz: return "laz";
    case SourceExportJob::Format::E57: return "e57";
    }
    return "las";
}

bool writeText(const QString& path, const QString& text, QString* error)
{
    QFile f(path);
    if (!f.open(QIODevice::WriteOnly | QIODevice::Truncate) || f.write(text.toUtf8()) < 0) {
        if (error) *error = QObject::tr("Cannot write %1").arg(path);
        return false;
    }
    return true;
}

} // namespace

// ─────────────────────────────────────────────────────────────────────────────

std::vector<int> SourceExport::sourceIds(const OocCloud& cloud)
{
    if (cloud.attrSchema() != OocAttrSchema::Multi) return {-1};
    std::vector<int> v;
    for (const auto& d : cloud.sources()) v.push_back(d.id);
    return v;
}

QString SourceExport::sourceName(const OocCloud& cloud, int id)
{
    const OocSourceDesc* d = cloud.source(id);
    if (d) return d->file;
    return QFileInfo(cloud.sourcePath()).fileName();
}

QString SourceExport::sourceFormatName(const OocCloud& cloud, int id)
{
    const ExportSource s = exportSource(cloud, id);
    if (s.schema == OocAttrSchema::RawLas) return "LAS";
    if (s.schema == OocAttrSchema::CanonicalE57) return "E57";
    return QString::fromUtf8("—");
}

uint64_t SourceExport::sourcePoints(const OocCloud& cloud, int id)
{
    return partPoints(cloud, id);
}

SourceRegistration SourceExport::registration(const OocCloud& cloud, int id)
{
    SourceRegistration r;
    const QJsonObject reg = sourceJson(cloud, id).value("registration").toObject();
    const QJsonArray m = reg.value("matrix").toArray();
    if (m.size() != 16) return r;
    double v[16];
    for (int i = 0; i < 16; ++i) v[i] = m[i].toDouble();
    Rigid3d T;
    if (!Rigid3d::fromMatrix(v, T)) return r;
    r.aligned = true;
    std::copy(v, v + 16, r.matrix);
    r.originalWktKnown = reg.contains("originalWkt");
    r.originalWkt = reg.value("originalWkt").toString();
    r.at = reg.value("at").toString();
    return r;
}

int SourceExport::lasFormat(const OocCloud& cloud, int id)
{
    const ExportSource s = exportSource(cloud, id);
    return s.schema == OocAttrSchema::RawLas ? static_cast<int>(s.lasFmt & 0x3F) : -1;
}

MaskCounts SourceExport::maskCounts(const OocCloud& cloud, const PointMask& mask, const std::vector<int>& ids)
{
    MaskCounts mc;
    for (int id : ids) mc.bySource[id];
    const bool multi = cloud.attrSchema() == OocAttrSchema::Multi;
    std::vector<uint8_t> buf;
    const int nodes = cloud.nodeCount();
    for (int n = 0; n < nodes; ++n) {
        const uint8_t* fl = mask.nodeFlags(n);
        const uint32_t count = cloud.nodeDataCount(n);
        if (!fl || count == 0) continue;
        auto tally = [&](MaskCounts::Per& per, uint32_t i) {
            const uint8_t f = fl[i];
            if (f & kFlagHidden) ++per.hidden;
            if (f & kFlagHasLabel) ++per.label[flagLabelId(f) & 63];
        };
        if (!multi) {
            MaskCounts::Per& per = mc.bySource[-1];
            for (uint32_t i = 0; i < count; ++i) tally(per, i);
            continue;
        }
        const uint8_t* block = cloud.nodeAttrView(n);
        if (!block) {
            if (!cloud.loadNodeAttr(n, buf) || buf.empty()) continue;
            block = buf.data();
        }
        const OocAttrRecords recs = cloud.attrRecords(n, block);
        if (!recs.valid()) continue;
        for (const OocAttrRecords::Run& r : recs.runs()) {
            auto it = mc.bySource.find(r.source);
            if (it == mc.bySource.end()) continue;
            for (uint32_t i = r.first; i < r.end && i < count; ++i) tally(it->second, i);
        }
    }
    return mc;
}

int SourceExport::suggestedClass(const QString& labelName)
{
    // ASPRS standard codes by the words a label is likely to carry (English and Italian).
    static const struct { const char* word; int code; } kTable[] = {
        {"unclassified", 1}, {"non classificat", 1}, {"ground", 2}, {"terreno", 2}, {"suolo", 2},
        {"low veg", 3}, {"medium veg", 4}, {"high veg", 5}, {"vegetation", 5}, {"vegetazione", 5},
        {"tree", 5}, {"albero", 5}, {"natural", 5}, {"building", 6}, {"edificio", 6}, {"fabbricato", 6},
        {"noise", 7}, {"rumore", 7}, {"water", 9}, {"acqua", 9}, {"rail", 10}, {"ferrovia", 10},
        {"road", 11}, {"strada", 11}, {"bridge", 17}, {"ponte", 17}, {"wire", 14}, {"cavo", 14},
        {"tower", 15}, {"traliccio", 15},
    };
    const QString n = labelName.toLower();
    for (const auto& e : kTable)
        if (n.contains(QLatin1String(e.word))) return e.code;
    return -1;
}

bool SourceExport::exportable(const OocCloud& cloud, int id)
{
    const ExportSource s = exportSource(cloud, id);
    return s.schema == OocAttrSchema::RawLas || s.schema == OocAttrSchema::CanonicalE57;
}

QString SourceExport::describe(const OocCloud& cloud, int id, SourceExportJob::Format format, bool combined)
{
    const ExportSource s = exportSource(cloud, id);
    const bool toLas = format != SourceExportJob::Format::E57;
    if (s.schema == OocAttrSchema::RawLas) {
        if (toLas && !combined)
            return QObject::tr("LAS → LAS: every record field, header and VLRs kept");
        if (toLas)
            return QObject::tr("LAS → LAS 1.4 (format 6/7): XYZ, intensity, returns, classification, flags, "
                               "scan angle, source id, GPS time, RGB; extra bytes and NIR dropped");
        return QObject::tr("LAS → E57: XYZ, intensity, colour, returns, GPS time; classification and "
                           "the other LAS fields have no E57 equivalent and are dropped");
    }
    if (s.schema == OocAttrSchema::CanonicalE57) {
        if (!toLas)
            return QObject::tr("E57 → E57: scans, poses, images and every stored field kept");
        return QObject::tr("E57 → LAS: XYZ, intensity, colour, returns, time (scan index as source id); "
                           "spherical coordinates, row/column, normals and images dropped");
    }
    return QObject::tr("No per-point records (imported geometry-only): cannot be exported");
}

QString SourceExport::fileName(const OocCloud& cloud, int id, const SourceExportJob& job)
{
    const SourceRegistration reg = registration(cloud, id);
    QString base = QFileInfo(sourceName(cloud, id)).completeBaseName();
    if (reg.aligned) base += job.frameFor(id) == SourceExportJob::Frame::Original ? "_original" : "_aligned";
    return base + "." + extensionOf(job.format);
}

bool SourceExport::run(const OocCloud& cloud, const SourceExportJob& job, QStringList* written, QString* error)
{
    if (job.sources.empty()) { if (error) *error = QObject::tr("No source chosen"); return false; }
#ifndef HAVE_E57
    if (job.format == SourceExportJob::Format::E57) {
        if (error) *error = QObject::tr("E57 export requires libE57Format");
        return false;
    }
#endif
    // ── What the mask adds ───────────────────────────────────────────────────
    PointRule rule;
    rule.mask = job.mask;
    rule.includeHidden = job.includeHidden;
    const bool toLasFile = job.format != SourceExportJob::Format::E57;
    if (job.mask && toLasFile)
        for (const auto& [label, code] : job.classOf)
            if (label >= 0 && label < 64 && code >= 0 && code <= 255) rule.classOf[label] = static_cast<int16_t>(code);
    const PointRule* rulePtr = rule.active() ? &rule : nullptr;
    if (rule.writesClass() && !job.combined) {
        // A LAS file of an older point format has 5 bits for the class.
        for (int id : job.sources) {
            const int fmt = lasFormat(cloud, id);
            if (fmt < 0 || fmt > 5) continue;
            for (int16_t c : rule.classOf)
                if (c > 31) {
                    if (error) *error = QObject::tr("%1 is LAS point format %2, whose classification holds 0–31; "
                                                    "a class code of %3 does not fit. Choose a lower code, or export it as one combined file (LAS 1.4).")
                                            .arg(sourceName(cloud, id)).arg(fmt).arg(c);
                    return false;
                }
        }
    }

    // ── The parts: each source and how it is placed ──────────────────────────
    std::vector<Part> parts;
    for (int id : job.sources) {
        if (!exportable(cloud, id)) {
            if (error) *error = describe(cloud, id, job.format, job.combined).prepend(sourceName(cloud, id) + ": ");
            return false;
        }
        Part p;
        p.id = id;
        p.rule = rulePtr;
        const SourceRegistration reg = registration(cloud, id);
        const QString own = id < 0 ? cloud.crsWkt() : cloud.sourceCrsWkt(id);
        p.crs = own.isEmpty() ? cloud.crsWkt() : own;
        if (reg.aligned && job.frameFor(id) == SourceExportJob::Frame::Original) {
            Rigid3d T;
            Rigid3d::fromMatrix(reg.matrix, T);
            const auto inv = T.inverse().toMatrix();
            std::copy(inv.begin(), inv.end(), p.T);
            p.moved = true;
            p.crs = reg.originalWkt;
            p.crsKnown = reg.originalWktKnown;
        }
        parts.push_back(p);
    }
    const QString ext = extensionOf(job.format);
    auto writeMatrix = [&](const QString& dataPath, const Part& p) -> bool {
        const SourceRegistration reg = registration(cloud, p.id);
        if (!job.writeMatrix || !reg.aligned) return true;
        Rigid3d T;
        Rigid3d::fromMatrix(reg.matrix, T);
        const QFileInfo fi(dataPath);
        QString path = fi.absolutePath() + "/" + fi.completeBaseName();
        if (job.combined && parts.size() > 1) path += "_" + QFileInfo(sourceName(cloud, p.id)).completeBaseName();
        path += "_registration.txt";
        if (!writeText(path, QString::fromStdString(rigidToText(T)), error)) return false;
        if (written) *written << path;
        return true;
    };

    // The class codes written, and what they mean, next to a LAS/LAZ file.
    auto writeLegend = [&](const QString& dataPath) -> bool {
        if (!rule.writesClass() || !job.mask || !toLasFile) return true;
        QString text = "code\tname\n";
        for (int l = 0; l < 64; ++l)
            if (rule.classOf[l] >= 0)
                text += QString("%1\t%2\n").arg(rule.classOf[l])
                            .arg(QString::fromLatin1(job.mask->label(l).name));
        const QFileInfo fi(dataPath);
        const QString path = fi.absolutePath() + "/" + fi.completeBaseName() + "_classes.txt";
        if (!writeText(path, text, error)) return false;
        if (written) *written << path;
        return true;
    };

    // ── All in one file ──────────────────────────────────────────────────────
    if (job.combined) {
        QString crs = parts.front().crs;
        for (const Part& p : parts)
            if (p.crs != crs) {
                bool allAligned = true;
                for (int id : job.sources) allAligned &= job.frameFor(id) == SourceExportJob::Frame::Aligned;
                crs = allAligned ? cloud.crsWkt() : QString();
                break;
            }
        bool ok = false;
        if (job.format == SourceExportJob::Format::E57) {
#ifdef HAVE_E57
            ok = writeGenericE57(cloud, parts, job.outPath, crs, job.preserveOrder, job.progress, error);
#endif
        } else if (job.format == SourceExportJob::Format::Las) {
            ok = writeGenericLas(cloud, parts, job.outPath, crs, job.progress, error);
        } else {
            QTemporaryDir tmp(QFileInfo(job.outPath).absolutePath() + "/.ooc_export_XXXXXX");
            const QString las = tmp.path() + "/intermediate.las";
            auto p1 = [cb = job.progress](int v) { if (cb) cb(v * 9 / 10); };
            ok = tmp.isValid() && writeGenericLas(cloud, parts, las, crs, p1, error);
            if (ok) {
                ExportOptions o;
                if (job.progress) o.progress = [cb = job.progress](int v) { cb(90 + v / 10); };
                ok = recompressToLaz(las, job.outPath, o, error);
            }
        }
        if (!ok) return false;
        if (written) *written << job.outPath;
        for (const Part& p : parts)
            if (!writeMatrix(job.outPath, p)) return false;
        if (!writeLegend(job.outPath)) return false;
        if (job.progress) job.progress(100);
        return true;
    }

    // ── One file per source ──────────────────────────────────────────────────
    if (job.outIsFile && parts.size() != 1) {
        if (error) *error = QObject::tr("One output file was given for %1 sources").arg(parts.size());
        return false;
    }
    const QString folder = job.outIsFile ? QFileInfo(job.outPath).absolutePath() : job.outPath;
    QDir dir(folder);
    if (!dir.exists() && !QDir().mkpath(folder)) {
        if (error) *error = QObject::tr("Cannot create the folder %1").arg(folder);
        return false;
    }
    QSet<QString> used;
    uint64_t total = 0, base = 0;
    for (const Part& p : parts) total += partPoints(cloud, p.id);
    for (const Part& p : parts) {
        QString name = job.outIsFile ? QFileInfo(job.outPath).fileName() : fileName(cloud, p.id, job);
        if (used.contains(name.toLower()))
            name = QFileInfo(name).completeBaseName() + QString("_%1.").arg(p.id) + ext;
        used.insert(name.toLower());
        const QString out = dir.filePath(name);
        const uint64_t n = partPoints(cloud, p.id);
        const int lo = total ? static_cast<int>(base * 100 / total) : 0;
        const int span = total ? std::max(1, static_cast<int>(n * 100 / total)) : 100;
        auto prog = [cb = job.progress, lo, span](int v) { if (cb) cb(std::min(99, lo + v * span / 100)); };

        const ExportSource src = exportSource(cloud, p.id);
        const bool nativeLas = src.schema == OocAttrSchema::RawLas && job.format != SourceExportJob::Format::E57;
        const bool nativeE57 = src.schema == OocAttrSchema::CanonicalE57 && job.format == SourceExportJob::Format::E57;
        bool ok = false;
        if (nativeLas || nativeE57) {
            ExportOptions o;
            o.sourceId = p.id;
            o.preserveOrder = job.preserveOrder;
            o.compress = job.format == SourceExportJob::Format::Laz;
            o.hasTransform = p.moved;
            std::copy(p.T, p.T + 16, o.transform);
            o.rule = p.rule;
            o.replaceCrs = p.moved;
            o.crsWkt = p.crs;
            o.progress = prog;
            ok = CloudWriter::exportTo(cloud, out, o, error);
        } else if (job.format == SourceExportJob::Format::E57) {
#ifdef HAVE_E57
            ok = writeGenericE57(cloud, {p}, out, p.crs, job.preserveOrder, prog, error);
#endif
        } else if (job.format == SourceExportJob::Format::Las) {
            ok = writeGenericLas(cloud, {p}, out, p.crs, prog, error);
        } else {
            QTemporaryDir tmp(dir.absolutePath() + "/.ooc_export_XXXXXX");
            const QString las = tmp.path() + "/intermediate.las";
            ok = tmp.isValid() && writeGenericLas(cloud, {p}, las, p.crs, prog, error);
            if (ok) ok = recompressToLaz(las, out, ExportOptions{}, error);
        }
        if (!ok) {
            if (error) error->prepend(sourceName(cloud, p.id) + ": ");
            return false;
        }
        if (written) *written << out;
        if (!writeMatrix(out, p)) return false;
        if (!writeLegend(out)) return false;
        base += n;
    }
    if (job.progress) job.progress(100);
    return true;
}
