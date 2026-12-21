#include "CloudReader.h"
#include "E57Metadata.h"
#include "BuildMetrics.h"
#include <QFileInfo>
#include <QFile>
#include <QDateTime>
#include <QDebug>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <fstream>
#include <cstring>
#include <cmath>
#include <algorithm>
#include <future>

#if defined(_OPENMP)
#  include <omp.h>
#endif

// ── Platform memory query (used by shouldUseStreaming/availableSystemMemoryBytes) ──
#if defined(_WIN32)
#  define WIN32_LEAN_AND_MEAN
#  define NOMINMAX
#  include <windows.h>
#elif defined(__APPLE__)
#  include <mach/mach.h>
#  include <mach/mach_host.h>
#  include <sys/sysctl.h>
#elif defined(__linux__)
#  include <fstream>
#  include <string>
#endif

// ── Optional E57 support ─────────────────────────────────────────────────────
#ifdef HAVE_E57
#  include <E57SimpleReader.h>
#endif

// ── Optional LAZ support ─────────────────────────────────────────────────────
//   laz-perf is preferred over PDAL for .laz, and not only because it is
//   already linked for the COPC backend: its reader hands back the raw,
//   decompressed LAS point record, which is exactly the byte string OOC1 v3
//   archives. Going through PDAL instead would mean reading the file as typed
//   dimensions and then re-encoding a LAS record from them — a lossy detour
//   through this code's understanding of the format, which extra bytes and
//   vendor-specific fields would not survive.
#ifdef HAVE_COPC
#  include <lazperf/readers.hpp>
#endif

// ── Optional PDAL support (fallback for .laz when laz-perf is absent) ────────
#ifdef HAVE_PDAL
#  include <pdal/PointTable.hpp>
#  include <pdal/PointView.hpp>
#  include <pdal/io/LasReader.hpp>
#  include <pdal/Dimension.hpp>
#endif

// ── Elevation colorisation (blue→green→red) ──────────────────────────────────
static void elevColor(float t, uint8_t& r, uint8_t& g, uint8_t& b)
{
    t = std::max(0.f, std::min(1.f, t));
    if (t < 0.5f) {
        float s = t * 2.f;
        r = 0; g = static_cast<uint8_t>(200 * s); b = static_cast<uint8_t>(200 * (1.f - s));
    } else {
        float s = (t - 0.5f) * 2.f;
        r = static_cast<uint8_t>(200 * s); g = static_cast<uint8_t>(200 * (1.f - s)); b = 0;
    }
}

// 16-bit → 8-bit: detect whether values are already in 0-255 range
static uint8_t scale8(uint16_t v)
{
    return v > 255 ? static_cast<uint8_t>(v >> 8) : static_cast<uint8_t>(v);
}

// Public wrappers so the COPC backend decodes colour exactly the same way.
void CloudReader::colorFromElevation(float t, uint8_t& r, uint8_t& g, uint8_t& b)
{
    elevColor(t, r, g, b);
}

uint8_t CloudReader::rgb16to8(uint16_t v) { return scale8(v); }

// ── canRead / read / buildOoc ─────────────────────────────────────────────────

bool CloudReader::canRead(const QString& path)
{
    const QString ext = QFileInfo(path).suffix().toLower();
    if (ext == "las") return true;
#ifdef HAVE_E57
    if (ext == "e57") return true;
#endif
#if defined(HAVE_COPC) || defined(HAVE_PDAL)
    if (ext == "laz") return true;
#endif
#ifdef HAVE_PDAL
    if (ext == "e57") return true;
#endif
    return false;
}

bool CloudReader::read(const QString& path, const OocSourceInfo& src,
                       BatchCb cb, QString* error)
{
    const QString ext = QFileInfo(path).suffix().toLower();

    if (ext == "las")  return readLas(path, src, cb, error);
#ifdef HAVE_E57
    if (ext == "e57")  return readE57(path, src, cb, error);
#endif
    if (ext == "laz") {
#ifdef HAVE_COPC
        return readLaz(path, src, cb, error);
#elif defined(HAVE_PDAL)
        return readPdal(path, src, cb, error);
#else
        if (error) *error = "LAZ support requires laz-perf (git submodule) or PDAL";
        return false;
#endif
    }
    if (error) *error = "Unsupported format: " + ext;
    return false;
}

bool CloudReader::buildOoc(const QString& srcPath, const QString& oocPath,
                           QString* error, const OocBuildParams& params,
                           const OocSourceInfo& src, BuildMetrics* metrics)
{
    PointSet all;
    all.stride = src.attrRecordStride();

    BuildMetrics::mark(metrics, "read");
    bool ok = read(srcPath, src, [&all](PointSet&& batch, int64_t /*total*/) {
        all.xyz.insert(all.xyz.end(), batch.xyz.begin(), batch.xyz.end());
        if (all.stride)
            all.attr.insert(all.attr.end(), batch.attr.begin(), batch.attr.end());
    }, error);
    if (!ok || all.empty()) return false;

    OocCloud cloud;
    cloud.setMetrics(metrics);
    if (!cloud.build(oocPath, std::move(all), params, src)) {
        if (error) *error = "OocCloud::build failed";
        return false;
    }
    return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// LAS — direct reader, no external dependencies
// Handles formats 0-3 (LAS 1.0-1.3) and 6-10 (LAS 1.4).
// ─────────────────────────────────────────────────────────────────────────────

#pragma pack(push, 1)
struct LasPublicHeader {
    char     sig[4];             //  0 "LASF"
    uint16_t fileSourceID;       //  4
    uint16_t globalEncoding;     //  6
    uint32_t projectID1;         //  8
    uint16_t projectID2;         // 12
    uint16_t projectID3;         // 14
    uint8_t  projectID4[8];      // 16
    uint8_t  vMajor;             // 24
    uint8_t  vMinor;             // 25
    char     systemId[32];       // 26
    char     genSoftware[32];    // 58
    uint16_t doy;                // 90
    uint16_t year;               // 92
    uint16_t headerSize;         // 94
    uint32_t offsetToPoints;     // 96
    uint32_t numVLRs;            // 100
    uint8_t  pointFormatID;      // 104
    uint16_t pointRecordLen;     // 105
    uint32_t legacyPtCount;      // 107
    uint32_t legacyPtByRet[5];  // 111
    double   scaleX;             // 131
    double   scaleY;             // 139
    double   scaleZ;             // 147
    double   offsetX;            // 155
    double   offsetY;            // 163
    double   offsetZ;            // 171
    double   maxX;               // 179
    double   minX;               // 187
    double   maxY;               // 195
    double   minY;               // 203
    double   maxZ;               // 211
    double   minZ;               // 219
    // LAS 1.4 fields follow at offset 227+
    uint64_t waveformOffset;     // 227
    uint64_t evlrOffset;         // 235
    uint32_t numEvlrs;           // 243
    uint64_t ptCount14;          // 247
    uint64_t ptByRet14[15];      // 255
};
#pragma pack(pop)

// Point count, preferring the 1.4 64-bit field when it is populated.
static int64_t lasPointCount(const LasPublicHeader& h)
{
    return (h.vMajor == 1 && h.vMinor >= 4 && h.ptCount14 > 0)
        ? static_cast<int64_t>(h.ptCount14)
        : static_cast<int64_t>(h.legacyPtCount);
}

// ── lasOrigin ────────────────────────────────────────────────────────────────
//   The local coordinate origin: the centre of the dataset bbox. Subtracting it
//   before casting to float32 preserves mm-level precision even for large UTM
//   coordinates (easting ~500 000 m, where a bare float32 has ~6 cm of spacing).
//
//   Every code path that touches LAS coordinates goes through this function —
//   peekBbox, probeLas and readLas alike. They used to each recompute the same
//   expression, which is a correctness trap: the bbox handed to buildStreaming
//   and the points streamed into it MUST be in the same frame, or points fall
//   outside the root cell and the octree silently loses them.
static void lasOrigin(const LasPublicHeader& h, double out[3])
{
    out[0] = (h.minX + h.maxX) * 0.5;
    out[1] = (h.minY + h.maxY) * 0.5;
    out[2] = (h.minZ + h.maxZ) * 0.5;
}

// Reads the public header of a LAS/LAZ file. Returns false if it is not one.
static bool readLasHeader(const QString& path, LasPublicHeader& hdr)
{
    std::ifstream f(path.toStdString(), std::ios::binary);
    if (!f) return false;
    hdr = LasPublicHeader{};
    f.read(reinterpret_cast<char*>(&hdr), std::min<size_t>(sizeof(hdr), 375));
    return std::string(hdr.sig, 4) == "LASF";
}

static int rgbOffsetForFormat(uint8_t fmt);

// ── LasPointDecoder ──────────────────────────────────────────────────────────
//   The one place a LAS/LAZ point record becomes a Point3f. readLas, readLaz
//   and CloudReader::pointDecoder all go through it, so a point rebuilt later
//   from its stored record is bit-identical to the one the reader emitted —
//   the streaming build relies on that to keep only the record in its
//   temporary files (see OocCloud::PointDecoder).
struct LasPointDecoder {
    double scale[3], offset[3], origin[3];
    int    rgbOff;
    bool   hasRgb;
    float  zmin, zrange;

    explicit LasPointDecoder(const LasPublicHeader& hdr)
    {
        scale[0]  = hdr.scaleX;  scale[1]  = hdr.scaleY;  scale[2]  = hdr.scaleZ;
        offset[0] = hdr.offsetX; offset[1] = hdr.offsetY; offset[2] = hdr.offsetZ;
        lasOrigin(hdr, origin);
        rgbOff = rgbOffsetForFormat(hdr.pointFormatID & 0x3F);
        hasRgb = (rgbOff >= 0 && rgbOff + 5 < hdr.pointRecordLen);
        zmin   = static_cast<float>(hdr.minZ - origin[2]);  // always ~-(Δz/2)
        zrange = static_cast<float>(hdr.maxZ - hdr.minZ);
    }

    Point3f operator()(const uint8_t* p) const
    {
        int32_t rawX, rawY, rawZ;
        std::memcpy(&rawX, p + 0, 4);
        std::memcpy(&rawY, p + 4, 4);
        std::memcpy(&rawZ, p + 8, 4);

        const float x = static_cast<float>(rawX * scale[0] + offset[0] - origin[0]);
        const float y = static_cast<float>(rawY * scale[1] + offset[1] - origin[1]);
        const float z = static_cast<float>(rawZ * scale[2] + offset[2] - origin[2]);

        uint8_t r, g, b;
        if (hasRgb) {
            uint16_t R, G, B;
            std::memcpy(&R, p + rgbOff,     2);
            std::memcpy(&G, p + rgbOff + 2, 2);
            std::memcpy(&B, p + rgbOff + 4, 2);
            r = scale8(R); g = scale8(G); b = scale8(B);
        } else {
            const float t = (zrange > 0) ? (z - zmin) / zrange : 0.5f;
            elevColor(t, r, g, b);
        }
        return {x, y, z, r, g, b, 0};
    }
};

OocCloud::PointDecoder CloudReader::pointDecoder(const QString& path, const OocSourceInfo& src)
{
    if (src.schema != OocAttrSchema::RawLas
        || (src.format != OocSourceFormat::Las && src.format != OocSourceFormat::Laz))
        return {};
    LasPublicHeader hdr{};
    if (!readLasHeader(path, hdr) || hdr.pointRecordLen != src.lasRecordLen) return {};
    const LasPointDecoder dec(hdr);
    return [dec](const uint8_t* recs, uint32_t stride, size_t n, Point3f* out) {
        for (size_t i = 0; i < n; ++i) out[i] = dec(recs + i * stride);
    };
}

// ── peekBbox ─────────────────────────────────────────────────────────────────
//   Reads bounding-box metadata from the file header only (no point data).
//   For LAS/LAZ the values come from the public header fields.
//   For E57 the per-scan cartesianBounds are transformed to world space by
//   applying each scan's pose, then unioned.
//   Returns valid=false on any error or unsupported format.

BboxInfo CloudReader::peekBbox(const QString& path)
{
    const QString ext = QFileInfo(path).suffix().toLower();
    BboxInfo info{};

    if (ext == "las" || ext == "laz") {
        LasPublicHeader hdr{};
        if (!readLasHeader(path, hdr)) return info;

        info.bmin[0] = static_cast<float>(hdr.minX);
        info.bmin[1] = static_cast<float>(hdr.minY);
        info.bmin[2] = static_cast<float>(hdr.minZ);
        info.bmax[0] = static_cast<float>(hdr.maxX);
        info.bmax[1] = static_cast<float>(hdr.maxY);
        info.bmax[2] = static_cast<float>(hdr.maxZ);
        info.estimatedPoints = lasPointCount(hdr);

        // Apply the same origin shift readLas() applies, so the bbox
        // coordinates match the streamed point coordinates.
        double origin[3];
        lasOrigin(hdr, origin);
        for (int k = 0; k < 3; ++k) {
            info.bmin[k] -= static_cast<float>(origin[k]);
            info.bmax[k] -= static_cast<float>(origin[k]);
        }
        info.valid = (info.estimatedPoints > 0);
    }
#ifdef HAVE_E57
    else if (ext == "e57") {
        try {
            e57::Reader reader(path.toStdString(), {});
            const int32_t sc = static_cast<int32_t>(reader.GetData3DCount());
            if (sc == 0) return info;

            // Origin shift = translation of scan 0 (matches readE57).
            e57::Data3D hdr0;
            reader.ReadData3D(0, hdr0);
            const double ox = hdr0.pose.translation.x;
            const double oy = hdr0.pose.translation.y;
            const double oz = hdr0.pose.translation.z;

            bool first = true;
            for (int32_t s = 0; s < sc; ++s) {
                e57::Data3D hdr;
                reader.ReadData3D(s, hdr);
                info.estimatedPoints += static_cast<int64_t>(hdr.pointCount);

                // Transform all 8 AABB corners by the scan pose to obtain
                // a world-space bounding box (same quaternion formula as readE57).
                const double qw = hdr.pose.rotation.w;
                const double qx = hdr.pose.rotation.x;
                const double qy = hdr.pose.rotation.y;
                const double qz = hdr.pose.rotation.z;
                const double tx = hdr.pose.translation.x - ox;
                const double ty = hdr.pose.translation.y - oy;
                const double tz = hdr.pose.translation.z - oz;

                const double lxs[2] = {hdr.cartesianBounds.xMinimum, hdr.cartesianBounds.xMaximum};
                const double lys[2] = {hdr.cartesianBounds.yMinimum, hdr.cartesianBounds.yMaximum};
                const double lzs[2] = {hdr.cartesianBounds.zMinimum, hdr.cartesianBounds.zMaximum};

                for (int ci = 0; ci < 8; ++ci) {
                    double lx = lxs[(ci>>0)&1];
                    double ly = lys[(ci>>1)&1];
                    double lz = lzs[(ci>>2)&1];
                    double c0 = qy*lz - qz*ly;
                    double c1 = qz*lx - qx*lz;
                    double c2 = qx*ly - qy*lx;
                    float wx = static_cast<float>(lx + 2.0*(qw*c0 + qy*c2 - qz*c1) + tx);
                    float wy = static_cast<float>(ly + 2.0*(qw*c1 + qz*c0 - qx*c2) + ty);
                    float wz = static_cast<float>(lz + 2.0*(qw*c2 + qx*c1 - qy*c0) + tz);

                    if (first) {
                        info.bmin[0] = info.bmax[0] = wx;
                        info.bmin[1] = info.bmax[1] = wy;
                        info.bmin[2] = info.bmax[2] = wz;
                        first = false;
                    } else {
                        info.bmin[0] = std::min(info.bmin[0], wx);
                        info.bmax[0] = std::max(info.bmax[0], wx);
                        info.bmin[1] = std::min(info.bmin[1], wy);
                        info.bmax[1] = std::max(info.bmax[1], wy);
                        info.bmin[2] = std::min(info.bmin[2], wz);
                        info.bmax[2] = std::max(info.bmax[2], wz);
                    }
                }
            }
            info.valid = !first;
        } catch (...) {}
    }
#endif

    return info;
}

// ── availableSystemMemoryBytes ───────────────────────────────────────────────
//   "Available" (not total) physical memory: what could realistically be
//   handed to a large allocation right now without swapping.

int64_t CloudReader::availableSystemMemoryBytes()
{
#if defined(_WIN32)
    MEMORYSTATUSEX st{};
    st.dwLength = sizeof(st);
    if (!GlobalMemoryStatusEx(&st)) return -1;
    return static_cast<int64_t>(st.ullAvailPhys);
#elif defined(__APPLE__)
    // free + inactive + speculative pages ≈ memory reclaimable/usable right now
    // (macOS keeps "free" itself deliberately low due to aggressive caching).
    mach_port_t host = mach_host_self();
    vm_size_t pageSize = 0;
    if (host_page_size(host, &pageSize) != KERN_SUCCESS) return -1;

    vm_statistics64_data_t vmStat{};
    mach_msg_type_number_t count = HOST_VM_INFO64_COUNT;
    if (host_statistics64(host, HOST_VM_INFO64,
                           reinterpret_cast<host_info64_t>(&vmStat), &count) != KERN_SUCCESS)
        return -1;

    uint64_t availPages = static_cast<uint64_t>(vmStat.free_count)
                        + static_cast<uint64_t>(vmStat.inactive_count)
                        + static_cast<uint64_t>(vmStat.speculative_count);
    return static_cast<int64_t>(availPages * pageSize);
#elif defined(__linux__)
    // /proc/meminfo's MemAvailable already accounts for reclaimable caches
    // (kernel ≥ 3.14); prefer it over MemFree.
    std::ifstream f("/proc/meminfo");
    if (!f) return -1;
    std::string key;
    int64_t valueKb = 0;
    std::string unit;
    while (f >> key >> valueKb >> unit) {
        if (key == "MemAvailable:")
            return valueKb * 1024;
    }
    return -1;
#else
    return -1;
#endif
}

// ── prescan ──────────────────────────────────────────────────────────────────
//   Double-buffered like readLas: the next chunk is read on another thread
//   while this one is decoded in parallel.
OocCloud::PrescanFn CloudReader::prescan(const QString& path, const OocSourceInfo& src)
{
    if (src.format != OocSourceFormat::Las) return {};
    LasPublicHeader hdr{};
    if (!readLasHeader(path, hdr) || std::string(hdr.sig, 4) != "LASF") return {};

    return [path, hdr](const OocCloud::PointsCb& cb) -> bool {
        std::ifstream f(path.toStdString(), std::ios::binary);
        if (!f) return false;
        f.seekg(hdr.offsetToPoints);
        const int64_t  nPts   = lasPointCount(hdr);
        const uint32_t recLen = hdr.pointRecordLen;
        const LasPointDecoder dec(hdr);

        constexpr size_t CHUNK = size_t{1} << 20;
        std::vector<uint8_t> bufA(CHUNK * recLen), bufB(CHUNK * recLen);
        std::vector<uint8_t>* cur = &bufA;
        std::vector<uint8_t>* nxt = &bufB;
        auto readChunk = [&f, recLen](std::vector<uint8_t>* b, int64_t want) -> size_t {
            if (want <= 0) return 0;
            f.read(reinterpret_cast<char*>(b->data()),
                   static_cast<std::streamsize>(static_cast<size_t>(want) * recLen));
            return static_cast<size_t>(f.gcount()) / recLen;
        };
        std::vector<Point3f> pts(CHUNK);

        int64_t done = 0;
        size_t  got  = readChunk(cur, std::min<int64_t>(static_cast<int64_t>(CHUNK), nPts));
        while (got > 0) {
            const int64_t after = nPts - done - static_cast<int64_t>(got);
            std::future<size_t> next;
            if (after > 0)
                next = std::async(std::launch::async, readChunk, nxt,
                                  std::min<int64_t>(static_cast<int64_t>(CHUNK), after));
            const uint8_t* base = cur->data();
#if defined(_OPENMP)
#           pragma omp parallel for schedule(static)
#endif
            for (int64_t i = 0; i < static_cast<int64_t>(got); ++i)
                pts[static_cast<size_t>(i)] = dec(base + static_cast<size_t>(i) * recLen);
            cb(pts.data(), got);
            done += static_cast<int64_t>(got);
            got = (after > 0) ? next.get() : 0;
            std::swap(cur, nxt);
        }
        return done == nPts;
    };
}

// ── reclaimableSystemMemoryBytes ─────────────────────────────────────────────
//   macOS: what Activity Monitor reports as available — physical memory minus
//   wired pages, anonymous (app) pages that are not purgeable, and the pages
//   the compressor occupies. Everything else is file cache.
int64_t CloudReader::reclaimableSystemMemoryBytes()
{
#if defined(__APPLE__)
    uint64_t total = 0;
    size_t   len   = sizeof(total);
    if (sysctlbyname("hw.memsize", &total, &len, nullptr, 0) != 0 || total == 0)
        return availableSystemMemoryBytes();

    mach_port_t host = mach_host_self();
    vm_size_t pageSize = 0;
    vm_statistics64_data_t vm{};
    mach_msg_type_number_t count = HOST_VM_INFO64_COUNT;
    if (host_page_size(host, &pageSize) != KERN_SUCCESS
        || host_statistics64(host, HOST_VM_INFO64,
                             reinterpret_cast<host_info64_t>(&vm), &count) != KERN_SUCCESS)
        return availableSystemMemoryBytes();

    const uint64_t anon = vm.internal_page_count > vm.purgeable_count
                        ? vm.internal_page_count - vm.purgeable_count : 0;
    const uint64_t used = (static_cast<uint64_t>(vm.wire_count) + anon
                         + static_cast<uint64_t>(vm.compressor_page_count)) * pageSize;
    const int64_t conservative = availableSystemMemoryBytes();
    const int64_t avail = used < total ? static_cast<int64_t>(total - used) : 0;
    return std::max(avail, conservative);
#else
    return availableSystemMemoryBytes();
#endif
}

// ── shouldUseStreaming ───────────────────────────────────────────────────────
//   Peak RAM for the in-memory path is roughly estimatedPoints × bytesPerPoint
//   (the accumulated point set), plus some overhead while OocCloud::build()
//   sorts and samples it. Comparing against a fraction of *available* (not
//   total) memory keeps a margin for the OS, other apps, and that overhead.

bool CloudReader::shouldUseStreaming(const BboxInfo& bbox, uint32_t bytesPerPoint)
{
    if (!bbox.valid) return false;

    constexpr int64_t FALLBACK_THRESHOLD_BYTES = 1'500'000'000LL; // used only if the OS query fails
    constexpr double   MEMORY_SAFETY_FACTOR    = 0.5;             // leave headroom for OS + build overhead

    const int64_t neededBytes = bbox.estimatedPoints * static_cast<int64_t>(bytesPerPoint);
    const int64_t availMem    = availableSystemMemoryBytes();
    const int64_t budgetBytes = (availMem > 0)
        ? static_cast<int64_t>(availMem * MEMORY_SAFETY_FACTOR)
        : FALLBACK_THRESHOLD_BYTES;

    return neededBytes > budgetBytes;
}

// RGB offsets within the point record for each format:
//   -1 = no colour, else = byte offset of first R uint16_t
static int rgbOffsetForFormat(uint8_t fmt)
{
    switch (fmt) {
        case 2:  return 20;    // X4+Y4+Z4+I2+flags2+cls1+scan1+src2 = 20
        case 3:  return 28;    // fmt2 + GPSTime8
        case 5:  return 28;    // fmt3 (same RGB position)
        case 7:  return 30;    // LAS 1.4: X4+Y4+Z4+I2+flags2+cls1+scan2+src2+gps8 = 30
        case 8:  return 30;    // fmt7 + NIR
        case 10: return 30;
        default: return -1;
    }
}

int CloudReader::rgbRecordOffset(uint8_t pointFormat)
{
    return rgbOffsetForFormat(pointFormat);
}

// ─────────────────────────────────────────────────────────────────────────────
//  probeSource — capturing what the source file knows about itself
// ─────────────────────────────────────────────────────────────────────────────

OocSourceInfo CloudReader::probeSource(const QString& path, bool storeSourceIndex)
{
    const QString ext = QFileInfo(path).suffix().toLower();
    if (ext == "las" || ext == "laz") return probeLas(path, storeSourceIndex);
#ifdef HAVE_E57
    if (ext == "e57") return probeE57(path, storeSourceIndex);
#endif
    return OocSourceInfo{};
}

static QJsonObject attrSchemaJson(const OocSourceInfo& src);
static QByteArray  jsonBlob(const QJsonObject& o);

void CloudReader::setStoreSourceIndex(OocSourceInfo& src, bool on)
{
    if (src.schema == OocAttrSchema::None) { src.storeSourceIndex = false; return; }
    if (src.storeSourceIndex == on) return;

    src.storeSourceIndex = on;
    for (auto& b : src.blobs) {
        if (b.tag == OocBlobTag::AttrSchema) {
            b.data = jsonBlob(attrSchemaJson(src));
            return;
        }
    }
    OocBlob b;
    b.tag  = OocBlobTag::AttrSchema;
    b.data = jsonBlob(attrSchemaJson(src));
    src.blobs.push_back(std::move(b));
}

// A provenance record for the source file itself. Not needed to reconstruct
// anything — it is there so that a .ooc received from someone else can say what
// it was made from and when, which is the first question anyone asks of a file
// they did not produce.
static QJsonObject sourceManifest(const QString& path, const char* format,
                                  int64_t pointCount)
{
    QFileInfo fi(path);
    QJsonObject m;
    m["sourceFile"]   = fi.fileName();
    m["sourceFormat"] = QString::fromLatin1(format);
    m["sourceBytes"]  = QString::number(fi.size());
    m["sourceMTime"]  = fi.lastModified().toUTC().toString(Qt::ISODate);
    m["pointCount"]   = QString::number(pointCount);
    m["importedAt"]   = QDateTime::currentDateTimeUtc().toString(Qt::ISODate);
    m["importedBy"]   = "PointSilva Core OOC1 v3 importer";
    return m;
}

// A JSON description of the per-point record layout, so that a consumer of this
// file does not have to own a copy of OocFormat.h to make sense of the
// attribute stream.
static QJsonObject attrSchemaJson(const OocSourceInfo& src)
{
    QJsonObject s;
    s["stride"] = static_cast<int>(src.attrRecordStride());

    if (src.schema == OocAttrSchema::RawLas) {
        s["schema"]            = "rawLas";
        s["lasPointFormat"]    = static_cast<int>(src.lasPointFormat);
        s["lasRecordLength"]   = static_cast<int>(src.lasRecordLen);
        s["note"]              = "record is the source LAS point data record, verbatim; "
                                 "scale/offset are in the LASH blob";
    } else if (src.schema == OocAttrSchema::CanonicalE57) {
        s["schema"] = "canonicalE57";
        QJsonArray fields;
        for (uint32_t b = 0; b < E57F_Count; ++b) {
            const uint32_t bit = 1u << b;
            if (!(src.canonFieldMask & bit)) continue;
            QJsonObject f;
            f["name"]   = QString::fromLatin1(oocE57FieldName(b));
            f["offset"] = oocE57FieldOffset(src.canonFieldMask,
                                            static_cast<OocE57Field>(bit));
            f["bytes"]  = static_cast<int>(oocE57FieldSize(b));
            fields.append(f);
        }
        s["fields"] = fields;
        s["note"]   = "cartesian/spherical values are in the SCANNER-LOCAL frame; "
                      "apply the scan pose from the E57S blob for world space";
    } else {
        s["schema"] = "none";
    }

    if (src.storeSourceIndex) {
        QJsonObject f;
        f["name"]   = "sourceIndex";
        f["offset"] = static_cast<int>(src.attrStride);
        f["bytes"]  = 8;
        f["note"]   = "uint64 index of this point in the source file";
        s["sourceIndex"] = f;
    }
    return s;
}

static QByteArray jsonBlob(const QJsonObject& o)
{
    return QJsonDocument(o).toJson(QJsonDocument::Compact);
}

// ── LAS/LAZ VLR walking ──────────────────────────────────────────────────────
//   A VLR is a 54-byte header followed by its payload; an EVLR is the same with
//   a 64-bit length, so 60 bytes. Only two things are extracted here — the OGC
//   WKT record — because everything else is preserved by copying the whole
//   region verbatim and never needs to be understood.

static constexpr int kVlrHeaderLen  = 54;
static constexpr int kEvlrHeaderLen = 60;

static QString findWktInVlrs(const QByteArray& region, bool extended)
{
    const int hdrLen = extended ? kEvlrHeaderLen : kVlrHeaderLen;
    int pos = 0;
    while (pos + hdrLen <= region.size()) {
        const char* p = region.constData() + pos;

        char userId[17] = {};
        std::memcpy(userId, p + 2, 16);

        uint16_t recordId = 0;
        std::memcpy(&recordId, p + 18, 2);

        uint64_t payloadLen = 0;
        if (extended) std::memcpy(&payloadLen, p + 20, 8);
        else { uint16_t l16 = 0; std::memcpy(&l16, p + 20, 2); payloadLen = l16; }

        const int payloadAt = pos + hdrLen;
        if (payloadLen > static_cast<uint64_t>(region.size() - payloadAt)) break;  // truncated

        // 2112 = OGC Coordinate System WKT, the only self-describing CRS record
        // in LAS. GeoTIFF key records (34735-34737) are preserved verbatim in
        // the VLR blob but not translated: doing so would mean shipping a
        // GeoTIFF key parser to produce something the file already contains.
        if (std::strcmp(userId, "LASF_Projection") == 0 && recordId == 2112) {
            QByteArray wkt(region.constData() + payloadAt, static_cast<int>(payloadLen));
            while (wkt.endsWith('\0')) wkt.chop(1);
            return QString::fromUtf8(wkt);
        }

        pos = payloadAt + static_cast<int>(payloadLen);
    }
    return {};
}

OocSourceInfo CloudReader::probeLas(const QString& path, bool storeSourceIndex)
{
    OocSourceInfo src;

    LasPublicHeader hdr{};
    if (!readLasHeader(path, hdr)) return src;

    const bool isLaz = (QFileInfo(path).suffix().toLower() == "laz");
    src.format = isLaz ? OocSourceFormat::Laz : OocSourceFormat::Las;
    lasOrigin(hdr, src.origin);

#if !defined(HAVE_COPC)
    if (isLaz) {
        // Without laz-perf the only .laz path is PDAL, which cannot hand back
        // raw records. Declaring no schema is the honest outcome: the import
        // still works, the file is still georeferenced, and it says plainly
        // that it carries no attributes rather than carrying wrong ones.
        qWarning() << "LAZ imported without laz-perf: attributes will not be preserved";
        return src;
    }
#endif

    // ── Per-point schema: the source record, verbatim ────────────────────────
    // The compression bit (0x80) is a property of the container, not of the
    // record layout, so it is masked off: the records this reader emits are
    // decompressed either way.
    src.schema           = OocAttrSchema::RawLas;
    src.lasPointFormat   = hdr.pointFormatID & 0x3F;
    src.lasRecordLen     = hdr.pointRecordLen;
    src.attrStride       = hdr.pointRecordLen;
    src.storeSourceIndex = storeSourceIndex;

    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) return src;

    // ── Public header, verbatim ──────────────────────────────────────────────
    // headerSize, not sizeof(LasPublicHeader): a 1.2 header is 227 bytes and a
    // 1.4 one is 375, and some writers extend it further. Copying exactly what
    // the file declares is what makes the copy faithful for versions this code
    // does not specifically know about.
    {
        f.seek(0);
        OocBlob b;
        b.tag  = OocBlobTag::LasHeader;
        b.data = f.read(hdr.headerSize);
        src.blobs.push_back(std::move(b));
    }

    // ── VLR region, verbatim ─────────────────────────────────────────────────
    QByteArray vlrRegion;
    if (hdr.offsetToPoints > hdr.headerSize) {
        f.seek(hdr.headerSize);
        vlrRegion = f.read(static_cast<qint64>(hdr.offsetToPoints) - hdr.headerSize);
        OocBlob b;
        b.tag  = OocBlobTag::LasVlrs;
        b.data = vlrRegion;
        src.blobs.push_back(std::move(b));
    }

    // ── EVLR region, verbatim (LAS 1.4) ──────────────────────────────────────
    QByteArray evlrRegion;
    if (hdr.vMajor == 1 && hdr.vMinor >= 4 && hdr.numEvlrs > 0 && hdr.evlrOffset > 0
        && static_cast<qint64>(hdr.evlrOffset) < f.size()) {
        f.seek(static_cast<qint64>(hdr.evlrOffset));
        evlrRegion = f.readAll();
        OocBlob b;
        b.tag  = OocBlobTag::LasEvlrs;
        b.data = evlrRegion;
        src.blobs.push_back(std::move(b));
    }
    f.close();

    // ── CRS ──────────────────────────────────────────────────────────────────
    src.crsWkt = findWktInVlrs(vlrRegion, /*extended=*/false);
    if (src.crsWkt.isEmpty())
        src.crsWkt = findWktInVlrs(evlrRegion, /*extended=*/true);

    // ── Descriptive blobs ────────────────────────────────────────────────────
    {
        OocBlob b;
        b.tag  = OocBlobTag::Manifest;
        b.data = jsonBlob(sourceManifest(path, isLaz ? "LAZ" : "LAS", lasPointCount(hdr)));
        src.blobs.push_back(std::move(b));
    }
    {
        OocBlob b;
        b.tag  = OocBlobTag::AttrSchema;
        b.data = jsonBlob(attrSchemaJson(src));
        src.blobs.push_back(std::move(b));
    }

    qInfo() << "probeLas:" << path << "fmt" << src.lasPointFormat
            << "recLen" << src.lasRecordLen
            << "VLRs" << vlrRegion.size() << "B, EVLRs" << evlrRegion.size() << "B"
            << (src.crsWkt.isEmpty() ? ", no WKT" : ", WKT present");
    return src;
}

// ─────────────────────────────────────────────────────────────────────────────
// LAS reader
// ─────────────────────────────────────────────────────────────────────────────

bool CloudReader::readLas(const QString& path, const OocSourceInfo& src,
                          BatchCb cb, QString* error)
{
    std::ifstream f(path.toStdString(), std::ios::binary);
    if (!f) { if (error) *error = "Cannot open: " + path; return false; }

    LasPublicHeader hdr{};
    // Read as much of the header as available (safe partial read).
    f.read(reinterpret_cast<char*>(&hdr), std::min<size_t>(sizeof(hdr), 375));

    if (std::string(hdr.sig, 4) != "LASF") {
        if (error) *error = "Not a LAS file (bad signature): " + path;
        return false;
    }

    const int64_t nPts = lasPointCount(hdr);
    if (nPts == 0) { if (error) *error = "LAS file has 0 points"; return false; }

    const LasPointDecoder dec(hdr);
    const bool hasRgb = dec.hasRgb;

    // ── Attribute emission ───────────────────────────────────────────────────
    const uint32_t stride    = src.attrRecordStride();
    const bool     wantAttr  = (src.schema == OocAttrSchema::RawLas && stride > 0);
    const uint32_t recLen    = hdr.pointRecordLen;

    if (wantAttr && src.attrStride != recLen) {
        if (error) *error = QString("LAS record length changed since probe (%1 vs %2)")
                                .arg(recLen).arg(src.attrStride);
        return false;
    }

    qInfo() << "LAS" << hdr.vMajor << "." << hdr.vMinor
            << " format" << (hdr.pointFormatID & 0x3F)
            << " points" << nPts
            << (hasRgb ? " with RGB" : " no RGB (elevation colour)")
            << (wantAttr ? " + raw records" : "");

    f.seekg(hdr.offsetToPoints);

    // ── Chunked read with parallel decode + read-ahead ───────────────────────
    // Two independent speed-ups over the naive read-then-decode-then-read loop:
    //   1. Read-ahead (double buffer): while the CPU decodes the current chunk,
    //      a background thread reads the *next* chunk from disk, so I/O and
    //      compute overlap instead of alternating (idle disk during decode,
    //      idle CPU during read).
    //   2. Parallel decode (OpenMP): the per-point scale/offset math, colour and
    //      attribute copy are embarrassingly parallel — each point i writes only
    //      its own slot, so the chunk is decoded across all cores with no
    //      synchronisation.
    const size_t CHUNK = 1u << 20;   // 1 M points/chunk

    std::vector<uint8_t> bufA(CHUNK * recLen), bufB(CHUNK * recLen);
    std::vector<uint8_t>* cur = &bufA;
    std::vector<uint8_t>* nxt = &bufB;

    // Reads up to `want` points into buffer `b`; returns how many were read.
    // Runs on this thread for the first chunk and on an async thread thereafter.
    auto readChunk = [&f, recLen](std::vector<uint8_t>* b, int64_t want) -> size_t {
        if (want <= 0) return 0;
        const size_t toRead = static_cast<size_t>(want);
        f.read(reinterpret_cast<char*>(b->data()),
               static_cast<std::streamsize>(toRead * recLen));
        return static_cast<size_t>(f.gcount()) / recLen;
    };

    PointSet batch;
    batch.stride = stride;
    int64_t totalRead = 0;

    // Prime the pipeline: read the first chunk synchronously.
    size_t got = readChunk(cur, std::min<int64_t>(static_cast<int64_t>(CHUNK), nPts));

    while (got > 0) {
        // Kick off the next chunk's read NOW so it overlaps the decode below.
        const int64_t remainingAfter = nPts - totalRead - static_cast<int64_t>(got);
        std::future<size_t> nextRead;
        if (remainingAfter > 0)
            nextRead = std::async(std::launch::async, readChunk, nxt,
                                  std::min<int64_t>(static_cast<int64_t>(CHUNK), remainingAfter));

        // Decode the current chunk in parallel: point i is fully independent.
        batch.resize(got);
        const uint8_t* base = cur->data();
        const int64_t  base_index = totalRead;
#if defined(_OPENMP)
#       pragma omp parallel for schedule(static)
#endif
        for (int64_t i = 0; i < static_cast<int64_t>(got); ++i) {
            const uint8_t* p = base + static_cast<size_t>(i) * recLen;

            batch.xyz[static_cast<size_t>(i)] = dec(p);

            if (wantAttr) {
                uint8_t* a = batch.attrAt(static_cast<size_t>(i));
                std::memcpy(a, p, recLen);
                if (src.storeSourceIndex) {
                    const uint64_t srcIdx = static_cast<uint64_t>(base_index + i);
                    std::memcpy(a + recLen, &srcIdx, 8);
                }
            }
        }

        totalRead += static_cast<int64_t>(got);
        cb(std::move(batch), nPts);   // consumer takes ownership; batch is refilled below
        batch = PointSet{};
        batch.stride = stride;

        // Collect the read-ahead result and flip buffers for the next iteration.
        got = (remainingAfter > 0) ? nextRead.get() : 0;
        std::swap(cur, nxt);
    }

    qInfo() << "LAS: read" << totalRead << "/" << nPts << "points";
    return totalRead > 0;
}

// ─────────────────────────────────────────────────────────────────────────────
// LAZ — via laz-perf, which yields the decompressed raw LAS record
// ─────────────────────────────────────────────────────────────────────────────

bool CloudReader::readLaz(const QString& path, const OocSourceInfo& src,
                          BatchCb cb, QString* error)
{
#ifndef HAVE_COPC
    (void)path; (void)src; (void)cb;
    if (error) *error = "LAZ support requires laz-perf (git submodule update --init)";
    return false;
#else
    LasPublicHeader hdr{};
    if (!readLasHeader(path, hdr)) {
        if (error) *error = "Not a LAZ file (bad signature): " + path;
        return false;
    }

    const int64_t nPts = lasPointCount(hdr);
    if (nPts == 0) { if (error) *error = "LAZ file has 0 points"; return false; }

    const LasPointDecoder dec(hdr);

    const uint32_t stride   = src.attrRecordStride();
    const bool     wantAttr = (src.schema == OocAttrSchema::RawLas && stride > 0);
    const size_t   recLen   = hdr.pointRecordLen;

    try {
        lazperf::reader::named_file lf(path.toStdString());

        // The decompressor writes one record at a time into a caller-owned
        // buffer, so unlike the LAS path there is no chunk to decode in
        // parallel: LAZ chunks are entropy-coded and strictly sequential.
        std::vector<char> rec(recLen);

        constexpr size_t BATCH = 1u << 18;   // 256 k points
        PointSet batch;
        batch.stride = stride;
        batch.reserve(BATCH);

        int64_t emitted = 0;
        for (int64_t i = 0; i < nPts; ++i) {
            lf.readPoint(rec.data());
            const uint8_t* p = reinterpret_cast<const uint8_t*>(rec.data());

            batch.xyz.push_back(dec(p));
            if (wantAttr) {
                const size_t at = batch.attr.size();
                batch.attr.resize(at + stride);
                std::memcpy(batch.attr.data() + at, p, recLen);
                if (src.storeSourceIndex) {
                    const uint64_t srcIdx = static_cast<uint64_t>(i);
                    std::memcpy(batch.attr.data() + at + recLen, &srcIdx, 8);
                }
            }

            if (batch.size() >= BATCH) {
                emitted += static_cast<int64_t>(batch.size());
                cb(std::move(batch), nPts);
                batch = PointSet{};
                batch.stride = stride;
                batch.reserve(BATCH);
            }
        }
        if (!batch.empty()) {
            emitted += static_cast<int64_t>(batch.size());
            cb(std::move(batch), nPts);
        }

        qInfo() << "LAZ: read" << emitted << "/" << nPts << "points"
                << (wantAttr ? "+ raw records" : "");
        return emitted > 0;

    } catch (const std::exception& ex) {
        if (error) *error = QString("LAZ error: %1").arg(ex.what());
        return false;
    }
#endif
}

// ─────────────────────────────────────────────────────────────────────────────
// E57 — requires libE57Format (https://github.com/asmaloney/libE57Format)
// ─────────────────────────────────────────────────────────────────────────────

#ifdef HAVE_E57

// ── e57XmlSection ────────────────────────────────────────────────────────────
//
//   An E57 file is not a flat byte stream: it is divided into fixed-size
//   physical pages whose last 4 bytes are a CRC, so the XML section's logical
//   bytes are interrupted every (pageSize − 4) bytes by a checksum that is not
//   part of the document. Copying [xmlPhysicalOffset, +xmlLogicalLength)
//   directly would splice those checksums into the middle of the XML and
//   produce a document that no parser will accept.
//
//   This walks the pages and reassembles the logical stream. The result is the
//   E57 metadata exactly as the writer emitted it — including any vendor
//   extension namespaces, which is the whole reason for storing it rather than
//   relying on the JSON projection alone.
static QByteArray e57XmlSection(const QString& path)
{
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) return {};

    // E57 file header: signature[8], versionMajor, versionMinor,
    // filePhysicalLength, xmlPhysicalOffset, xmlLogicalLength, pageSize.
    QByteArray head = f.read(48);
    if (head.size() < 48 || std::memcmp(head.constData(), "ASTM-E57", 8) != 0) return {};

    uint64_t xmlOffset = 0, xmlLength = 0, pageSize = 0;
    std::memcpy(&xmlOffset, head.constData() + 24, 8);
    std::memcpy(&xmlLength, head.constData() + 32, 8);
    std::memcpy(&pageSize,  head.constData() + 40, 8);

    if (pageSize < 8 || xmlLength == 0 || xmlLength > (1ull << 30)) return {};
    const uint64_t logicalPerPage = pageSize - 4;

    QByteArray xml;
    xml.reserve(static_cast<int>(xmlLength));

    uint64_t phys      = xmlOffset;
    uint64_t remaining = xmlLength;
    while (remaining > 0) {
        const uint64_t offInPage = phys % pageSize;
        if (offInPage >= logicalPerPage) {     // sitting on the CRC: skip to next page
            phys += pageSize - offInPage;
            continue;
        }
        const uint64_t take = std::min(logicalPerPage - offInPage, remaining);
        if (!f.seek(static_cast<qint64>(phys))) return {};
        const QByteArray chunk = f.read(static_cast<qint64>(take));
        if (static_cast<uint64_t>(chunk.size()) != take) return {};
        xml.append(chunk);
        phys      += take;
        remaining -= take;
    }
    return xml;
}

// The union of fields present across all scans. A single record layout for the
// whole file costs a few unused bytes on scans that lack a field, and buys the
// alternative's absence: per-scan layouts would mean the attribute stride
// varying point by point, which the node payload — a flat array — cannot express.
static uint32_t e57UnionFieldMask(e57::Reader& reader, int32_t scanCount)
{
    uint32_t mask = 0;
    for (int32_t s = 0; s < scanCount; ++s) {
        e57::Data3D h;
        reader.ReadData3D(s, h);
        const auto& pf = h.pointFields;

        if (pf.cartesianXField || pf.cartesianYField || pf.cartesianZField)
            mask |= E57F_Cartesian;
        if (pf.sphericalRangeField || pf.sphericalAzimuthField || pf.sphericalElevationField)
            mask |= E57F_Spherical;
        if (pf.timeStampField)   mask |= E57F_TimeStamp;
        if (pf.intensityField)   mask |= E57F_Intensity;
        if (pf.normalXField || pf.normalYField || pf.normalZField)
            mask |= E57F_Normals;
        if (pf.rowIndexField || pf.columnIndexField) mask |= E57F_RowCol;
        if (pf.colorRedField || pf.colorGreenField || pf.colorBlueField)
            mask |= E57F_ColorRgb16;
        if (pf.returnIndexField || pf.returnCountField) mask |= E57F_Returns;
        if (pf.cartesianInvalidStateField || pf.sphericalInvalidStateField ||
            pf.isIntensityInvalidField || pf.isColorInvalidField ||
            pf.isTimeStampInvalidField)
            mask |= E57F_InvalidFlags;
    }
    // Which scan a point came from is not a property the source records
    // per-point — it is implied by the file's structure, which the octree
    // destroys. Without it a multi-scan file cannot be reassembled at all, so
    // it is synthesised here and stored like any other field.
    if (scanCount > 1) mask |= E57F_ScanIndex;
    return mask;
}

#endif // HAVE_E57

OocSourceInfo CloudReader::probeE57(const QString& path, bool storeSourceIndex)
{
    OocSourceInfo src;
#ifndef HAVE_E57
    (void)path; (void)storeSourceIndex;
    return src;
#else
    try {
        e57::Reader reader(path.toStdString(), {});
        const int32_t scanCount = static_cast<int32_t>(reader.GetData3DCount());
        if (scanCount == 0) return src;

        src.format           = OocSourceFormat::E57;
        src.schema           = OocAttrSchema::CanonicalE57;
        src.canonFieldMask   = e57UnionFieldMask(reader, scanCount);
        src.attrStride       = oocE57RecordSize(src.canonFieldMask);
        src.storeSourceIndex = storeSourceIndex;

        // Local origin = translation of scan 0 (keeps float32 precision for
        // terrestrial scanner data that is already in a local frame).
        {
            e57::Data3D hdr0;
            reader.ReadData3D(0, hdr0);
            src.origin[0] = hdr0.pose.translation.x;
            src.origin[1] = hdr0.pose.translation.y;
            src.origin[2] = hdr0.pose.translation.z;
        }

        // ── Root metadata + CRS ──────────────────────────────────────────────
        e57::E57Root root;
        reader.GetE57Root(root);
        src.crsWkt = QString::fromStdString(root.coordinateMetadata);

        // ── Scan headers, as JSON ────────────────────────────────────────────
        int64_t totalPts = 0;
        QJsonArray scans;
        for (int32_t s = 0; s < scanCount; ++s) {
            e57::Data3D h;
            reader.ReadData3D(s, h);
            totalPts += static_cast<int64_t>(h.pointCount);
            scans.append(e57Data3DToJson(h));
        }
        {
            QJsonObject o;
            o["formatName"]         = QString::fromStdString(root.formatName);
            o["guid"]               = QString::fromStdString(root.guid);
            o["versionMajor"]       = static_cast<int>(root.versionMajor);
            o["versionMinor"]       = static_cast<int>(root.versionMinor);
            o["e57LibraryVersion"]  = QString::fromStdString(root.e57LibraryVersion);
            o["coordinateMetadata"] = QString::fromStdString(root.coordinateMetadata);
            o["scans"]              = scans;

            OocBlob b;
            b.tag  = OocBlobTag::E57Scans;
            b.data = jsonBlob(o);
            src.blobs.push_back(std::move(b));
        }

        // ── XML section, verbatim ────────────────────────────────────────────
        {
            QByteArray xml = e57XmlSection(path);
            if (!xml.isEmpty()) {
                OocBlob b;
                b.tag  = OocBlobTag::E57Xml;
                b.data = std::move(xml);
                src.blobs.push_back(std::move(b));
            } else {
                qWarning() << "probeE57: could not extract the XML section of" << path
                           << "— the JSON scan headers still describe the file, but "
                              "vendor extensions will not survive an export";
            }
        }

        // ── Image2D headers and payloads ─────────────────────────────────────
        // The photographs are the largest optional thing an E57 carries and the
        // easiest to overlook. They are stored one blob per image, tagged with
        // their index, so a viewer that does not care never pays to read them.
        const int64_t imgCount = reader.GetImage2DCount();
        if (imgCount > 0) {
            QJsonArray images;
            for (int64_t i = 0; i < imgCount; ++i) {
                e57::Image2D img;
                if (!reader.ReadImage2D(i, img)) continue;

                e57::Image2DProjection proj = e57::ProjectionVisual;
                e57::Image2DType type = e57::ImageNone, maskType = e57::ImageNone,
                                 visualType = e57::ImageNone;
                int64_t w = 0, h = 0, bytes = 0;
                QJsonObject meta = e57Image2DToJson(img);

                if (reader.GetImage2DSizes(i, proj, type, w, h, bytes, maskType, visualType)
                    && bytes > 0 && type != e57::ImageNone) {
                    QByteArray data(static_cast<int>(bytes), Qt::Uninitialized);
                    const int64_t got =
                        reader.ReadImage2DData(i, proj, type, data.data(), 0, bytes);
                    if (got == bytes) {
                        OocBlob b;
                        b.tag   = OocBlobTag::E57ImgData;
                        b.flags = static_cast<uint32_t>(i);
                        b.data  = std::move(data);
                        src.blobs.push_back(std::move(b));

                        meta["blobIndex"] = static_cast<int>(i);
                        meta["projection"] = static_cast<int>(proj);
                        meta["imageType"]  = static_cast<int>(type);
                        meta["imageBytes"] = QString::number(bytes);
                    }
                }
                images.append(meta);
            }
            if (!images.isEmpty()) {
                QJsonObject o;
                o["images"] = images;
                OocBlob b;
                b.tag  = OocBlobTag::E57Images;
                b.data = jsonBlob(o);
                src.blobs.push_back(std::move(b));
            }
        }

        // ── Descriptive blobs ────────────────────────────────────────────────
        {
            OocBlob b;
            b.tag  = OocBlobTag::Manifest;
            b.data = jsonBlob(sourceManifest(path, "E57", totalPts));
            src.blobs.push_back(std::move(b));
        }
        {
            OocBlob b;
            b.tag  = OocBlobTag::AttrSchema;
            b.data = jsonBlob(attrSchemaJson(src));
            src.blobs.push_back(std::move(b));
        }

        qInfo() << "probeE57:" << path << scanCount << "scan(s),"
                << imgCount << "image(s), stride" << src.attrRecordStride() << "B/pt";
        return src;

    } catch (const std::exception& ex) {
        qWarning() << "probeE57 failed:" << ex.what();
        return OocSourceInfo{};
    }
#endif
}

bool CloudReader::readE57(const QString& path, const OocSourceInfo& src,
                          BatchCb cb, QString* error)
{
#ifndef HAVE_E57
    (void)path; (void)src; (void)cb;
    if (error) *error = "E57 support not compiled (requires libE57Format ≥ 3.0)";
    return false;
#else
    try {
        e57::Reader reader(path.toStdString(), {});
        const int32_t scanCount = static_cast<int32_t>(reader.GetData3DCount());
        if (scanCount == 0) { if (error) *error = "E57 file has no scans"; return false; }

        // ── Pass 0: accumulate total point count for progress ────────────────
        int64_t totalPts = 0;
        for (int32_t s = 0; s < scanCount; ++s) {
            e57::Data3D hdr;
            reader.ReadData3D(s, hdr);
            totalPts += static_cast<int64_t>(hdr.pointCount);
        }
        qInfo() << "E57:" << scanCount << "scans," << totalPts << "pts —" << path;

        // Local origin = translation of scan 0. Taken from `src` when it was
        // probed, so the streamed coordinates land in the same frame as the
        // bbox peekBbox() computed — see the note on lasOrigin().
        double originX = 0, originY = 0, originZ = 0;
        {
            e57::Data3D hdr0;
            reader.ReadData3D(0, hdr0);
            originX = hdr0.pose.translation.x;
            originY = hdr0.pose.translation.y;
            originZ = hdr0.pose.translation.z;
        }

        // ── Attribute record layout ──────────────────────────────────────────
        const uint32_t stride   = src.attrRecordStride();
        const bool     wantAttr = (src.schema == OocAttrSchema::CanonicalE57 && stride > 0);
        const uint32_t mask     = src.canonFieldMask;

        const int offCart  = wantAttr ? oocE57FieldOffset(mask, E57F_Cartesian)    : -1;
        const int offSph   = wantAttr ? oocE57FieldOffset(mask, E57F_Spherical)    : -1;
        const int offTime  = wantAttr ? oocE57FieldOffset(mask, E57F_TimeStamp)    : -1;
        const int offInt   = wantAttr ? oocE57FieldOffset(mask, E57F_Intensity)    : -1;
        const int offNorm  = wantAttr ? oocE57FieldOffset(mask, E57F_Normals)      : -1;
        const int offRC    = wantAttr ? oocE57FieldOffset(mask, E57F_RowCol)       : -1;
        const int offCol   = wantAttr ? oocE57FieldOffset(mask, E57F_ColorRgb16)   : -1;
        const int offScan  = wantAttr ? oocE57FieldOffset(mask, E57F_ScanIndex)    : -1;
        const int offRet   = wantAttr ? oocE57FieldOffset(mask, E57F_Returns)      : -1;
        const int offFlags = wantAttr ? oocE57FieldOffset(mask, E57F_InvalidFlags) : -1;

        const int64_t CHUNK = 65536;
        uint64_t globalIndex = 0;

        for (int32_t s = 0; s < scanCount; ++s) {
            e57::Data3D hdr;
            reader.ReadData3D(s, hdr);
            const auto& pf = hdr.pointFields;

            // Scan pose (quaternion + translation, scanner→world)
            const double qw = hdr.pose.rotation.w;
            const double qx = hdr.pose.rotation.x;
            const double qy = hdr.pose.rotation.y;
            const double qz = hdr.pose.rotation.z;
            const double ptx = hdr.pose.translation.x;
            const double pty = hdr.pose.translation.y;
            const double ptz = hdr.pose.translation.z;

            const bool hasCart  = pf.cartesianXField && pf.cartesianYField && pf.cartesianZField;
            const bool hasSph   = pf.sphericalRangeField && pf.sphericalAzimuthField
                               && pf.sphericalElevationField;
            const bool hasColor = pf.colorRedField || pf.colorGreenField || pf.colorBlueField
                               || (hdr.colorLimits.colorRedMaximum > 0.0);

            // Elevation range for fallback colouring (from header bounding box)
            const double zMin = hdr.cartesianBounds.zMinimum;
            const double zMax = hdr.cartesianBounds.zMaximum;
            const double zRng = (zMax > zMin) ? zMax - zMin : 1.0;

            // ── I/O buffers ──────────────────────────────────────────────────
            //   Doubles, not floats: an E57 coordinate is a double in the file,
            //   and reading it into a float would quantise the archived value
            //   before it ever reached the attribute record. The render point
            //   is float either way — that copy is derived, and cheap to redo.
            std::vector<double>   bx(CHUNK), by(CHUNK), bz(CHUNK);
            std::vector<double>   sr(CHUNK), sa(CHUNK), se(CHUNK);
            std::vector<double>   bintens(CHUNK), btime(CHUNK);
            std::vector<uint16_t> br(CHUNK, 0), bg(CHUNK, 0), bb(CHUNK, 0);
            std::vector<int32_t>  brow(CHUNK, 0), bcol(CHUNK, 0);
            std::vector<int8_t>   bretIdx(CHUNK, 0), bretCnt(CHUNK, 0);
            std::vector<float>    bnx(CHUNK), bny(CHUNK), bnz(CHUNK);
            std::vector<int8_t>   invCart(CHUNK, 0), invSph(CHUNK, 0),
                                  invInt(CHUNK, 0), invCol(CHUNK, 0), invTime(CHUNK, 0);

            // Only channels the scan actually declares get a pointer: the
            // library fills exactly those, and asking for one the prototype
            // lacks is an error rather than a no-op.
            e57::Data3DPointsDouble pd{};
            if (hasCart) {
                pd.cartesianX = bx.data();
                pd.cartesianY = by.data();
                pd.cartesianZ = bz.data();
            }
            if (pf.cartesianInvalidStateField) pd.cartesianInvalidState = invCart.data();
            if (hasSph) {
                pd.sphericalRange     = sr.data();
                pd.sphericalAzimuth   = sa.data();
                pd.sphericalElevation = se.data();
            }
            if (pf.sphericalInvalidStateField) pd.sphericalInvalidState = invSph.data();
            if (pf.intensityField)          pd.intensity = bintens.data();
            if (pf.isIntensityInvalidField) pd.isIntensityInvalid = invInt.data();
            if (pf.colorRedField)   pd.colorRed   = br.data();
            if (pf.colorGreenField) pd.colorGreen = bg.data();
            if (pf.colorBlueField)  pd.colorBlue  = bb.data();
            if (pf.isColorInvalidField) pd.isColorInvalid = invCol.data();
            if (pf.rowIndexField)    pd.rowIndex    = brow.data();
            if (pf.columnIndexField) pd.columnIndex = bcol.data();
            if (pf.returnIndexField) pd.returnIndex = bretIdx.data();
            if (pf.returnCountField) pd.returnCount = bretCnt.data();
            if (pf.timeStampField)          pd.timeStamp = btime.data();
            if (pf.isTimeStampInvalidField) pd.isTimeStampInvalid = invTime.data();
            if (pf.normalXField) pd.normalX = bnx.data();
            if (pf.normalYField) pd.normalY = bny.data();
            if (pf.normalZField) pd.normalZ = bnz.data();

            // ── Stream points ────────────────────────────────────────────────
            auto cvr = reader.SetUpData3DPointsData(s, CHUNK, pd);

            PointSet batch;
            batch.stride = stride;
            batch.reserve(static_cast<size_t>(CHUNK));
            int64_t got = 0;

            while ((got = static_cast<int64_t>(cvr.read())) > 0) {
                for (int64_t i = 0; i < got; ++i) {
                    const uint64_t myIndex = globalIndex + static_cast<uint64_t>(i);

                    double lx = 0, ly = 0, lz = 0;
                    if (hasCart) {
                        lx = bx[i]; ly = by[i]; lz = bz[i];
                    } else if (hasSph) {
                        // A spherical-only scan has no cartesian triple to draw.
                        // Deriving one here is what makes such files viewable at
                        // all; the archived record keeps the spherical values, so
                        // nothing is lost to the conversion.
                        const double r = sr[i], az = sa[i], el = se[i];
                        const double ce = std::cos(el);
                        lx = r * ce * std::cos(az);
                        ly = r * ce * std::sin(az);
                        lz = r * std::sin(el);
                    }

                    const bool skip = (pf.cartesianInvalidStateField && invCart[i])
                                   || (!hasCart && pf.sphericalInvalidStateField && invSph[i]);

                    // Apply quaternion rotation + translation (scanner→world).
                    // Formula: v' = v + 2q_w*(q_v × v) + 2*(q_v × (q_v × v))
                    const double cx_ = qy*lz - qz*ly;
                    const double cy_ = qz*lx - qx*lz;
                    const double cz_ = qx*ly - qy*lx;
                    const double gx  = lx + 2.0*(qw*cx_ + qy*cz_ - qz*cy_) + ptx;
                    const double gy  = ly + 2.0*(qw*cy_ + qz*cx_ - qx*cz_) + pty;
                    const double gz  = lz + 2.0*(qw*cz_ + qx*cy_ - qy*cx_) + ptz;

                    uint8_t r, g, b;
                    if (hasColor && !(pf.isColorInvalidField && invCol[i])) {
                        // E57 colours are uint16, scaled to the scan's colorLimits.
                        // Most scanners use full [0, 65535]; >> 8 gives 8-bit.
                        r = scale8(br[i]); g = scale8(bg[i]); b = scale8(bb[i]);
                    } else {
                        const float t = static_cast<float>((gz - zMin) / zRng);
                        elevColor(t, r, g, b);
                    }

                    // ── Invalid returns ──────────────────────────────────────
                    //   A scan's declared pointCount includes them, and its
                    //   row/column grid is indexed by them: dropping one shifts
                    //   every subsequent point in the grid and makes the scan
                    //   unreconstructable. So when the archive can record the
                    //   invalid flag, the point is kept.
                    //
                    //   The cost is visible, and worth stating plainly: an
                    //   invalid return usually carries (0,0,0), so those points
                    //   render as a cluster at the scanner origin. Geometry-only
                    //   imports keep the old behaviour and drop them, because
                    //   nothing downstream would ever need them back.
                    if (skip && !(wantAttr && (mask & E57F_InvalidFlags))) continue;

                    batch.xyz.push_back({
                        static_cast<float>(gx - originX),
                        static_cast<float>(gy - originY),
                        static_cast<float>(gz - originZ),
                        r, g, b, 0
                    });

                    if (wantAttr) {
                        const size_t at = batch.attr.size();
                        batch.attr.resize(at + stride);
                        uint8_t* a = batch.attr.data() + at;
                        std::memset(a, 0, stride);

                        if (offCart >= 0 && hasCart) {
                            std::memcpy(a + offCart,      &lx, 8);
                            std::memcpy(a + offCart + 8,  &ly, 8);
                            std::memcpy(a + offCart + 16, &lz, 8);
                        }
                        if (offSph >= 0 && hasSph) {
                            std::memcpy(a + offSph,      &sr[i], 8);
                            std::memcpy(a + offSph + 8,  &sa[i], 8);
                            std::memcpy(a + offSph + 16, &se[i], 8);
                        }
                        if (offTime >= 0 && pf.timeStampField)
                            std::memcpy(a + offTime, &btime[i], 8);
                        if (offInt >= 0 && pf.intensityField)
                            std::memcpy(a + offInt, &bintens[i], 8);
                        if (offNorm >= 0 && pf.normalXField) {
                            std::memcpy(a + offNorm,     &bnx[i], 4);
                            std::memcpy(a + offNorm + 4, &bny[i], 4);
                            std::memcpy(a + offNorm + 8, &bnz[i], 4);
                        }
                        if (offRC >= 0) {
                            std::memcpy(a + offRC,     &brow[i], 4);
                            std::memcpy(a + offRC + 4, &bcol[i], 4);
                        }
                        if (offCol >= 0) {
                            std::memcpy(a + offCol,     &br[i], 2);
                            std::memcpy(a + offCol + 2, &bg[i], 2);
                            std::memcpy(a + offCol + 4, &bb[i], 2);
                        }
                        if (offScan >= 0) {
                            const uint16_t si = static_cast<uint16_t>(s);
                            std::memcpy(a + offScan, &si, 2);
                        }
                        if (offRet >= 0) {
                            a[offRet]     = static_cast<uint8_t>(bretIdx[i]);
                            a[offRet + 1] = static_cast<uint8_t>(bretCnt[i]);
                        }
                        if (offFlags >= 0) {
                            a[offFlags]     = static_cast<uint8_t>(invCart[i]);
                            a[offFlags + 1] = static_cast<uint8_t>(invSph[i]);
                            a[offFlags + 2] = static_cast<uint8_t>(invInt[i]);
                            a[offFlags + 3] = static_cast<uint8_t>(invCol[i]);
                            a[offFlags + 4] = static_cast<uint8_t>(invTime[i]);
                        }
                        if (src.storeSourceIndex)
                            std::memcpy(a + src.attrStride, &myIndex, 8);
                    }
                }
                globalIndex += static_cast<uint64_t>(got);

                cb(std::move(batch), totalPts);
                batch = PointSet{};
                batch.stride = stride;
                batch.reserve(static_cast<size_t>(CHUNK));
            }
            cvr.close();
        }
        return true;

    } catch (const e57::E57Exception& ex) {
        if (error) *error = QString("E57 error: %1").arg(ex.what());
        return false;
    } catch (const std::exception& ex) {
        if (error) *error = ex.what();
        return false;
    }
#endif
}

// ─────────────────────────────────────────────────────────────────────────────
// PDAL — LAZ fallback when laz-perf is not available
// cmake: find_package(PDAL) → PDAL_LIBRARIES, PDAL_INCLUDE_DIRS
//        add_compile_definitions(HAVE_PDAL)
// NOTE: PDAL loads the whole file into its PointTable; for >100M points
//       this may exhaust RAM. It also cannot hand back raw records, so this
//       path is geometry-only — probeLas() declares no schema when it is the
//       one that will be used.
// ─────────────────────────────────────────────────────────────────────────────

bool CloudReader::readPdal(const QString& path, const OocSourceInfo& src,
                           BatchCb cb, QString* error)
{
#ifndef HAVE_PDAL
    (void)path; (void)src; (void)cb;
    if (error) *error = "LAZ support requires laz-perf or PDAL";
    return false;
#else
    if (src.hasAttributes()) {
        if (error) *error = "The PDAL fallback cannot preserve per-point attributes; "
                            "build with laz-perf to import .laz losslessly";
        return false;
    }
    try {
        pdal::LasReader reader;
        pdal::Options   opts;
        opts.add("filename", path.toStdString());
        reader.setOptions(opts);

        pdal::PointTable table;
        reader.prepare(table);
        pdal::PointViewSet views = reader.execute(table);

        bool hasDimR = table.layout()->hasDim(pdal::Dimension::Id::Red);

        for (auto& view : views) {
            const pdal::PointId N = view->size();
            if (N == 0) continue;

            // Compute bbox for local origin
            double xmin =  1e18, ymin =  1e18, zmin =  1e18;
            double xmax = -1e18, ymax = -1e18, zmax = -1e18;
            for (pdal::PointId i = 0; i < N; ++i) {
                double x = view->getFieldAs<double>(pdal::Dimension::Id::X, i);
                double y = view->getFieldAs<double>(pdal::Dimension::Id::Y, i);
                double z = view->getFieldAs<double>(pdal::Dimension::Id::Z, i);
                xmin=std::min(xmin,x); xmax=std::max(xmax,x);
                ymin=std::min(ymin,y); ymax=std::max(ymax,y);
                zmin=std::min(zmin,z); zmax=std::max(zmax,z);
            }
            double ox = (xmin+xmax)*0.5, oy = (ymin+ymax)*0.5, oz = (zmin+zmax)*0.5;
            double zrng = zmax - zmin;

            const size_t CHUNK = 65536;
            PointSet batch;
            batch.reserve(CHUNK);

            for (pdal::PointId i = 0; i < N; ++i) {
                double x = view->getFieldAs<double>(pdal::Dimension::Id::X, i) - ox;
                double y = view->getFieldAs<double>(pdal::Dimension::Id::Y, i) - oy;
                double z = view->getFieldAs<double>(pdal::Dimension::Id::Z, i) - oz;

                uint8_t r, g, b;
                if (hasDimR) {
                    uint16_t R = view->getFieldAs<uint16_t>(pdal::Dimension::Id::Red,   i);
                    uint16_t G = view->getFieldAs<uint16_t>(pdal::Dimension::Id::Green, i);
                    uint16_t B = view->getFieldAs<uint16_t>(pdal::Dimension::Id::Blue,  i);
                    r = scale8(R); g = scale8(G); b = scale8(B);
                } else {
                    float t = (zrng > 0) ? static_cast<float>((z + oz - zmin) / zrng) : 0.5f;
                    elevColor(t, r, g, b);
                }

                batch.xyz.push_back({static_cast<float>(x), static_cast<float>(y),
                                     static_cast<float>(z), r, g, b, 0});

                if (batch.size() >= CHUNK) {
                    cb(std::move(batch), static_cast<int64_t>(N));
                    batch = PointSet{};
                    batch.reserve(CHUNK);
                }
            }
            if (!batch.empty()) cb(std::move(batch), static_cast<int64_t>(N));
        }
        return true;
    } catch (std::exception& ex) {
        if (error) *error = QString("PDAL error: %1").arg(ex.what());
        return false;
    }
#endif
}
