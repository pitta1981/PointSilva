#include "ICloudSource.h"
#include "OocCloud.h"
#include "Potree1Cloud.h"
#include "Potree2Cloud.h"
#ifdef HAVE_COPC
#  include "CopcCloud.h"
#endif

#include <QFileInfo>
#include <fstream>

// ─────────────────────────────────────────────────────────────────────────────
//  Backend selection
// ─────────────────────────────────────────────────────────────────────────────
//   Every backend is chosen by CONTENT, not by extension: ".laz" says nothing
//   about whether a file carries a COPC hierarchy, and a mis-detection would
//   surface much later as a confusing parse error. The extension is only used
//   as a tie-break hint when a sniff is inconclusive. The two Potree backends
//   are directory-based formats, so their "file" is really the fixed entry
//   point of that directory (metadata.json / cloud.js); the sniff matches on
//   that exact filename plus a light content check.

namespace {

bool hasOocMagic(const QString& path)
{
    std::ifstream f(path.toStdString(), std::ios::binary);
    if (!f) return false;
    uint32_t magic = 0;
    f.read(reinterpret_cast<char*>(&magic), sizeof(magic));
    return f && magic == OOC_MAGIC;
}

} // namespace

std::unique_ptr<ICloudSource> openCloudSource(const QString& path, QString* error)
{
    QFileInfo fi(path);
    if (!fi.exists() || !fi.isFile()) {
        if (error) *error = "No such file: " + path;
        return nullptr;
    }

    // ── Native OOC1 octree ───────────────────────────────────────────────────
    if (hasOocMagic(path)) {
        auto c = std::make_unique<OocCloud>();
        if (!c->load(path)) {
            if (error) *error = "Failed to load OOC octree: " + path;
            return nullptr;
        }
        return c;
    }

    // ── COPC (LAZ 1.4 with a copc info VLR) ──────────────────────────────────
#ifdef HAVE_COPC
    if (CopcCloud::isCopcFile(path)) {
        auto c = std::make_unique<CopcCloud>();
        QString err;
        if (!c->load(path, &err)) {
            if (error) *error = "Failed to load COPC file: " + err;
            return nullptr;
        }
        return c;
    }
#endif

    // ── Potree 2.0 (metadata.json + octree.bin + hierarchy.bin) ─────────────
    if (Potree2Cloud::isPotree2File(path)) {
        auto c = std::make_unique<Potree2Cloud>();
        QString err;
        if (!c->load(path, &err)) {
            if (error) *error = "Failed to load Potree 2.0 dataset: " + err;
            return nullptr;
        }
        return c;
    }

    // ── Potree 1.x (cloud.js + one .bin file per node) ───────────────────────
    if (Potree1Cloud::isPotree1File(path)) {
        auto c = std::make_unique<Potree1Cloud>();
        QString err;
        if (!c->load(path, &err)) {
            if (error) *error = "Failed to load Potree 1.x dataset: " + err;
            return nullptr;
        }
        return c;
    }

    const QString ext = fi.suffix().toLower();
    if (error) {
#ifdef HAVE_COPC
        if (ext == "laz")
            *error = "This .laz file has no COPC hierarchy, so it cannot be "
                     "viewed in place. Import it to convert it to .ooc.";
        else
#endif
            *error = QString("Not a directly viewable cloud (%1). "
                             "Supported in place: .ooc"
#ifdef HAVE_COPC
                             ", COPC .laz"
#endif
                             ", Potree metadata.json, Potree cloud.js"
                             ).arg(ext.isEmpty() ? "no extension" : "." + ext);
    }
    return nullptr;
}

bool isDirectlyViewable(const QString& path)
{
    if (!QFileInfo(path).isFile()) return false;
    if (hasOocMagic(path)) return true;
#ifdef HAVE_COPC
    if (CopcCloud::isCopcFile(path)) return true;
#endif
    if (Potree2Cloud::isPotree2File(path)) return true;
    if (Potree1Cloud::isPotree1File(path)) return true;
    return false;
}
