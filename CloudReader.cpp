#include "CloudReader.h"
#include <QFileInfo>
#include <QDebug>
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

// ── Optional PDAL support (covers LAZ and can replace LAS/E57 if available) ─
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

// ── canRead / read / buildOoc ─────────────────────────────────────────────────

bool CloudReader::canRead(const QString& path)
{
    const QString ext = QFileInfo(path).suffix().toLower();
    if (ext == "las") return true;
#ifdef HAVE_E57
    if (ext == "e57") return true;
#endif
#ifdef HAVE_PDAL
    if (ext == "laz" || ext == "e57") return true;
#endif
    return false;
}

bool CloudReader::read(const QString& path, BatchCb cb, QString* error)
{
    const QString ext = QFileInfo(path).suffix().toLower();

    if (ext == "las")  return readLas(path, cb, error);
#ifdef HAVE_E57
    if (ext == "e57")  return readE57(path, cb, error);
#endif
#ifdef HAVE_PDAL
    if (ext == "laz")  return readPdal(path, cb, error);
#else
    if (ext == "laz") {
        if (error) *error = "LAZ support requires PDAL (cmake: find_package(PDAL))";
        return false;
    }
#endif
    if (error) *error = "Unsupported format: " + ext;
    return false;
}

bool CloudReader::buildOoc(const QString& srcPath, const QString& oocPath, QString* error)
{
    std::vector<Point3f> allPts;
    bool ok = read(srcPath, [&allPts](std::vector<Point3f>&& batch, int64_t /*total*/) {
        allPts.insert(allPts.end(), batch.begin(), batch.end());
    }, error);
    if (!ok || allPts.empty()) return false;

    OocCloud cloud;
    if (!cloud.build(oocPath, std::move(allPts))) {
        if (error) *error = "OocCloud::build failed";
        return false;
    }
    return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// LAS — direct reader, no external dependencies
// Handles formats 0-3 (LAS 1.0-1.3) and 6-8 (LAS 1.4).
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
        std::ifstream f(path.toStdString(), std::ios::binary);
        if (!f) return info;
        LasPublicHeader hdr{};
        f.read(reinterpret_cast<char*>(&hdr), std::min<size_t>(sizeof(hdr), 375));
        if (std::string(hdr.sig, 4) != "LASF") return info;

        info.bmin[0] = static_cast<float>(hdr.minX);
        info.bmin[1] = static_cast<float>(hdr.minY);
        info.bmin[2] = static_cast<float>(hdr.minZ);
        info.bmax[0] = static_cast<float>(hdr.maxX);
        info.bmax[1] = static_cast<float>(hdr.maxY);
        info.bmax[2] = static_cast<float>(hdr.maxZ);
        info.estimatedPoints = (hdr.vMajor == 1 && hdr.vMinor >= 4 && hdr.ptCount14 > 0)
            ? static_cast<int64_t>(hdr.ptCount14)
            : static_cast<int64_t>(hdr.legacyPtCount);

        // Apply the same origin shift that readLas() applies so the bbox
        // coordinates match the streamed point coordinates.
        double originX = (hdr.minX + hdr.maxX) * 0.5;
        double originY = (hdr.minY + hdr.maxY) * 0.5;
        double originZ = (hdr.minZ + hdr.maxZ) * 0.5;
        for (int k = 0; k < 3; ++k) {
            double o = (k == 0) ? originX : (k == 1) ? originY : originZ;
            info.bmin[k] -= static_cast<float>(o);
            info.bmax[k] -= static_cast<float>(o);
        }
        info.valid = (info.estimatedPoints > 0);
    }
#ifdef HAVE_E57
    else if (ext == "e57") {
        try {
            e57::Reader reader(path.toStdString(), {});
            const int32_t sc = reader.GetData3DCount();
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
                info.estimatedPoints += hdr.pointCount;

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

// ── shouldUseStreaming ───────────────────────────────────────────────────────
//   Peak RAM for the in-memory path is roughly estimatedPoints * sizeof(Point3f)
//   (the accumulated vector), plus some overhead while OocCloud::build() sorts
//   and samples it. Comparing against a fraction of *available* (not total)
//   memory keeps a margin for the OS, other apps, and that build overhead.

bool CloudReader::shouldUseStreaming(const BboxInfo& bbox)
{
    if (!bbox.valid) return false;

    constexpr int64_t FALLBACK_THRESHOLD_BYTES = 1'500'000'000LL; // used only if the OS query fails
    constexpr double   MEMORY_SAFETY_FACTOR    = 0.5;             // leave headroom for OS + build overhead

    const int64_t neededBytes = bbox.estimatedPoints * static_cast<int64_t>(sizeof(Point3f));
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

bool CloudReader::readLas(const QString& path, BatchCb cb, QString* error)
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

    int64_t nPts = (hdr.vMajor == 1 && hdr.vMinor >= 4 && hdr.ptCount14 > 0)
                 ? static_cast<int64_t>(hdr.ptCount14)
                 : static_cast<int64_t>(hdr.legacyPtCount);

    if (nPts == 0) { if (error) *error = "LAS file has 0 points"; return false; }

    int rgbOff = rgbOffsetForFormat(hdr.pointFormatID);
    bool hasRgb = (rgbOff >= 0 && rgbOff + 5 < hdr.pointRecordLen);

    // Local coordinate origin: centre of the dataset bbox.
    // Subtracting this before casting to float32 preserves mm-level precision
    // even for large UTM coordinates (easting ~500 000 m).
    double originX = (hdr.minX + hdr.maxX) * 0.5;
    double originY = (hdr.minY + hdr.maxY) * 0.5;
    double originZ = (hdr.minZ + hdr.maxZ) * 0.5;
    float  zmin    = static_cast<float>(hdr.minZ - originZ);  // always ~-(Δz/2)
    float  zrange  = static_cast<float>(hdr.maxZ - hdr.minZ);

    qInfo() << "LAS" << hdr.vMajor << "." << hdr.vMinor
            << " format" << hdr.pointFormatID
            << " points" << nPts
            << (hasRgb ? " with RGB" : " no RGB (elevation colour)");

    f.seekg(hdr.offsetToPoints);

    // ── Chunked read with parallel decode + read-ahead ───────────────────────
    // Two independent speed-ups over the naive read-then-decode-then-read loop:
    //   1. Read-ahead (double buffer): while the CPU decodes the current chunk,
    //      a background thread reads the *next* chunk from disk, so I/O and
    //      compute overlap instead of alternating (idle disk during decode,
    //      idle CPU during read).
    //   2. Parallel decode (OpenMP): the per-point scale/offset math and colour
    //      are embarrassingly parallel — each point i writes only batch[i], so
    //      the chunk is decoded across all cores with no synchronisation.
    // Larger chunks (vs the old 64 k) amortise per-iteration and thread-spawn
    // overhead and give OpenMP enough work per parallel region.
    const size_t recLen = hdr.pointRecordLen;
    const size_t CHUNK  = 1u << 20;   // 1 M points/chunk (~record-len × 1 MB)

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

    std::vector<Point3f> batch;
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
#if defined(_OPENMP)
#       pragma omp parallel for schedule(static)
#endif
        for (int64_t i = 0; i < static_cast<int64_t>(got); ++i) {
            const uint8_t* p = base + static_cast<size_t>(i) * recLen;

            int32_t rawX, rawY, rawZ;
            std::memcpy(&rawX, p + 0, 4);
            std::memcpy(&rawY, p + 4, 4);
            std::memcpy(&rawZ, p + 8, 4);

            float x = static_cast<float>(rawX * hdr.scaleX + hdr.offsetX - originX);
            float y = static_cast<float>(rawY * hdr.scaleY + hdr.offsetY - originY);
            float z = static_cast<float>(rawZ * hdr.scaleZ + hdr.offsetZ - originZ);

            uint8_t r, g, b;
            if (hasRgb) {
                uint16_t R, G, B;
                std::memcpy(&R, p + rgbOff,     2);
                std::memcpy(&G, p + rgbOff + 2, 2);
                std::memcpy(&B, p + rgbOff + 4, 2);
                r = scale8(R); g = scale8(G); b = scale8(B);
            } else {
                float t = (zrange > 0) ? (z - zmin) / zrange : 0.5f;
                elevColor(t, r, g, b);
            }

            batch[static_cast<size_t>(i)] = {x, y, z, r, g, b, 0};
        }

        totalRead += static_cast<int64_t>(got);
        cb(std::move(batch), nPts);   // consumer copies elements out; buffer is reused

        // Collect the read-ahead result and flip buffers for the next iteration.
        got = (remainingAfter > 0) ? nextRead.get() : 0;
        std::swap(cur, nxt);
    }

    qInfo() << "LAS: read" << totalRead << "/" << nPts << "points";
    return totalRead > 0;
}

// ─────────────────────────────────────────────────────────────────────────────
// E57 — requires libE57Format (https://github.com/asmaloney/libE57Format)
// cmake: find_package(E57Format) → target E57Format::E57Format
//        add_compile_definitions(HAVE_E57)
// ─────────────────────────────────────────────────────────────────────────────

bool CloudReader::readE57(const QString& path, BatchCb cb, QString* error)
{
#ifndef HAVE_E57
    (void)path; (void)cb;
    if (error) *error = "E57 support not compiled (requires libE57Format ≥ 3.0)";
    return false;
#else
    // ── libE57Format ≥ 3.0 Simple API ───────────────────────────────────────
    // API reference: https://github.com/asmaloney/libE57Format
    //
    // If you have a 2.x build: rename  read()→ReadData(), close()→Close(),
    // and replace the Data3DPointsData struct call with positional arguments.
    try {
        e57::Reader reader(path.toStdString(), {});
        const int32_t scanCount = reader.GetData3DCount();

        // ── Pass 0: accumulate total point count for progress ────────────────
        int64_t totalPts = 0;
        for (int32_t s = 0; s < scanCount; ++s) {
            e57::Data3D hdr;
            reader.ReadData3D(s, hdr);
            totalPts += hdr.pointCount;
        }
        qInfo() << "E57:" << scanCount << "scans," << totalPts << "pts —" << path;

        // Local origin = translation of scan 0 (keeps float32 precision for
        // terrestrial scanner data that is already in a local frame).
        double originX = 0, originY = 0, originZ = 0;
        {
            e57::Data3D hdr0;
            reader.ReadData3D(0, hdr0);
            originX = hdr0.pose.translation.x;
            originY = hdr0.pose.translation.y;
            originZ = hdr0.pose.translation.z;
        }

        const int64_t CHUNK = 65536;

        for (int32_t s = 0; s < scanCount; ++s) {
            e57::Data3D hdr;
            reader.ReadData3D(s, hdr);

            // Scan pose (quaternion + translation, scanner→world)
            const double qw = hdr.pose.rotation.w;
            const double qx = hdr.pose.rotation.x;
            const double qy = hdr.pose.rotation.y;
            const double qz = hdr.pose.rotation.z;
            const double ptx = hdr.pose.translation.x;
            const double pty = hdr.pose.translation.y;
            const double ptz = hdr.pose.translation.z;

            // Detect colour presence via the per-scan colour limits.
            // colorLimits.colorRedMaximum > 0 iff colour data is present.
            bool hasColor = (hdr.colorLimits.colorRedMaximum > 0.0);

            // Elevation range for fallback colouring (from header bounding box)
            double zMin = hdr.cartesianBounds.zMinimum;
            double zMax = hdr.cartesianBounds.zMaximum;
            double zRng = (zMax > zMin) ? zMax - zMin : 1.0;

            // ── I/O buffers ──────────────────────────────────────────────────
            std::vector<float>    bx(CHUNK), by(CHUNK), bz(CHUNK);
            std::vector<int8_t>   binvalid(CHUNK, 0);
            std::vector<uint16_t> br(CHUNK, 0), bg(CHUNK, 0), bb(CHUNK, 0);
            std::vector<int8_t>   bcInvalid(CHUNK, 0);

            // Fill the Data3DPointsFloat struct (only set pointers for
            // channels we actually want; library reads only those).
            e57::Data3DPointsFloat pd{};
            pd.cartesianX            = bx.data();
            pd.cartesianY            = by.data();
            pd.cartesianZ            = bz.data();
            pd.cartesianInvalidState = binvalid.data();
            if (hasColor) {
                pd.colorRed        = br.data();
                pd.colorGreen      = bg.data();
                pd.colorBlue       = bb.data();
                pd.isColorInvalid  = bcInvalid.data();
            }

            // ── Stream points ────────────────────────────────────────────────
            auto cvr = reader.SetUpData3DPointsData(s, CHUNK, pd);

            std::vector<Point3f> batch;
            batch.reserve(CHUNK);
            int64_t got = 0;

            while ((got = cvr.read()) > 0) {
                for (int64_t i = 0; i < got; ++i) {
                    if (binvalid[i]) continue;   // skip invalid returns

                    double lx = bx[i], ly = by[i], lz = bz[i];

                    // Apply quaternion rotation + translation (scanner→world).
                    // Formula: v' = v + 2q_w*(q_v × v) + 2*(q_v × (q_v × v))
                    double cx_ = qy*lz - qz*ly;
                    double cy_ = qz*lx - qx*lz;
                    double cz_ = qx*ly - qy*lx;
                    double gx  = lx + 2.0*(qw*cx_ + qy*cz_ - qz*cy_) + ptx;
                    double gy  = ly + 2.0*(qw*cy_ + qz*cx_ - qx*cz_) + pty;
                    double gz  = lz + 2.0*(qw*cz_ + qx*cy_ - qy*cx_) + ptz;

                    uint8_t r, g, b;
                    if (hasColor && !bcInvalid[i]) {
                        // E57 colours are uint16, scaled to the scan's colorLimits.
                        // Most scanners use full [0, 65535]; >> 8 gives 8-bit.
                        r = scale8(br[i]);
                        g = scale8(bg[i]);
                        b = scale8(bb[i]);
                    } else {
                        float t = static_cast<float>((gz - zMin) / zRng);
                        elevColor(t, r, g, b);
                    }

                    batch.push_back({
                        static_cast<float>(gx - originX),
                        static_cast<float>(gy - originY),
                        static_cast<float>(gz - originZ),
                        r, g, b, 0
                    });
                }
                cb(std::move(batch), totalPts);
                batch.clear();
                batch.reserve(CHUNK);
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
// PDAL — handles LAZ (and everything else as a fallback)
// cmake: find_package(PDAL) → PDAL_LIBRARIES, PDAL_INCLUDE_DIRS
//        add_compile_definitions(HAVE_PDAL)
// NOTE: PDAL loads the whole file into its PointTable; for >100M points
//       this may exhaust RAM. Use the direct LAS reader for large .las files.
// ─────────────────────────────────────────────────────────────────────────────

bool CloudReader::readPdal(const QString& path, BatchCb cb, QString* error)
{
#ifndef HAVE_PDAL
    (void)path; (void)cb;
    if (error) *error = "LAZ support requires PDAL (cmake: find_package(PDAL))";
    return false;
#else
    try {
        pdal::LasReader reader;
        pdal::Options   opts;
        opts.add("filename", path.toStdString());
        reader.setOptions(opts);

        pdal::PointTable table;
        reader.prepare(table);
        pdal::PointViewSet views = reader.execute(table);

        bool hasDimR = table.layout()->hasDim(pdal::Dimension::Id::Red);
        bool hasDimI = table.layout()->hasDim(pdal::Dimension::Id::Intensity);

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
            std::vector<Point3f> batch;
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

                batch.push_back({static_cast<float>(x), static_cast<float>(y),
                                 static_cast<float>(z), r, g, b, 0});

                if (batch.size() >= CHUNK) {
                    cb(std::move(batch), static_cast<int64_t>(N));
                    batch.clear(); batch.reserve(CHUNK);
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
