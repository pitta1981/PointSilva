#include "RustImporter.h"
#include "BuildMetrics.h"
#include <QByteArray>
#include <QDebug>
#include <QFileInfo>
#include <algorithm>
#include <cstdlib>
#include <thread>

#ifdef HAVE_RUST_IMPORTER
#  include <ooc_import.h>
#endif

#if defined(__APPLE__)
#  include <sys/sysctl.h>
#endif
#if !defined(_WIN32)
#  include <sys/resource.h>
#endif

namespace {

int g_preferred = -1;   // -1 = not set, 0 = C++, 1 = Rust

// Same policy as builderThreadCount() in OocCloud.cpp: OMP_NUM_THREADS wins;
// on Apple Silicon the performance cores only (the build is bandwidth-bound
// and waiting on E-cores costs more than they add).
int builderThreads()
{
    if (const char* env = std::getenv("OMP_NUM_THREADS")) {
        const int n = std::atoi(env);
        if (n > 0) return n;
    }
    const int hw = std::max(1u, std::thread::hardware_concurrency());
#if defined(__APPLE__)
    int    pcores = 0;
    size_t sz     = sizeof(pcores);
    if (sysctlbyname("hw.perflevel0.logicalcpu", &pcores, &sz, nullptr, 0) == 0 && pcores > 0)
        return std::min(hw, pcores);
#endif
    return static_cast<int>(hw);
}

// Same as pieceFileLimit() in OocCloud.cpp: raise the soft open-file limit so
// the streaming build can keep one file per piece open.
int pieceFileLimit()
{
#if defined(_WIN32)
    return 500;
#else
    struct rlimit rl{};
    if (getrlimit(RLIMIT_NOFILE, &rl) == 0) {
        rlim_t want = 10240;
        if (rl.rlim_max != RLIM_INFINITY) want = std::min<rlim_t>(want, rl.rlim_max);
        if (rl.rlim_cur < want) {
            rl.rlim_cur = want;
            setrlimit(RLIMIT_NOFILE, &rl);
            getrlimit(RLIMIT_NOFILE, &rl);
        }
        return static_cast<int>(std::max<rlim_t>(
            64, rl.rlim_cur > 256 ? rl.rlim_cur - 128 : rl.rlim_cur / 2));
    }
    return 128;
#endif
}

#ifdef HAVE_RUST_IMPORTER
struct CallbackState {
    const RustImporter::ProgressFn* progress = nullptr;
    const RustImporter::PhaseFn*    phaseFn  = nullptr;
    BuildMetrics*                   metrics  = nullptr;
};

int32_t onProgress(void* user, int64_t done, int64_t total)
{
    auto* st = static_cast<CallbackState*>(user);
    if (st->progress && *st->progress) return (*st->progress)(done, total) ? 1 : 0;
    return 1;
}

void onLog(void*, int32_t level, const char* msg)
{
    if (level == 0) qInfo().noquote()    << msg;
    else            qWarning().noquote() << msg;
}

void onPhase(void* user, const char* phase)
{
    auto* st = static_cast<CallbackState*>(user);
    BuildMetrics::mark(st->metrics, phase);
    if (st->phaseFn && *st->phaseFn) (*st->phaseFn)(QString::fromUtf8(phase));
}
#endif

} // namespace

namespace RustImporter {

bool compiledIn()
{
#ifdef HAVE_RUST_IMPORTER
    return true;
#else
    return false;
#endif
}

QString version()
{
#ifdef HAVE_RUST_IMPORTER
    return QString::fromUtf8(ooc_rs_version());
#else
    return {};
#endif
}

bool handles(const QString& path)
{
#ifdef HAVE_RUST_IMPORTER
    return ooc_rs_handles(path.toUtf8().constData()) != 0;
#else
    (void)path;
    return false;
#endif
}

void setPreferred(bool useRust) { g_preferred = useRust ? 1 : 0; }

bool shouldUse(const QString& path)
{
    if (!compiledIn() || !handles(path)) return false;
    if (g_preferred >= 0) return g_preferred == 1;
    if (const char* env = std::getenv("OOC_IMPORTER")) {
        const QByteArray v = QByteArray(env).trimmed().toLower();
        if (v == "cpp" || v == "c++" || v == "legacy") return false;
    }
    return true;
}

bool probe(const QString& path, OocSourceInfo& summary, BboxInfo& bbox, QString* error)
{
#ifdef HAVE_RUST_IMPORTER
    OocRsProbe p{};
    char err[1024] = {};
    if (!ooc_rs_probe(path.toUtf8().constData(), summary.storeSourceIndex ? 1 : 0,
                      &p, err, sizeof(err))) {
        if (error) *error = QString::fromUtf8(err);
        return false;
    }
    const bool storeIdx = summary.storeSourceIndex;
    summary = OocSourceInfo{};
    summary.format          = static_cast<OocSourceFormat>(p.format);
    summary.schema          = static_cast<OocAttrSchema>(p.schema);
    summary.attrStride      = p.attr_stride;
    summary.canonFieldMask  = p.canon_field_mask;
    summary.lasRecordLen    = p.las_record_len;
    summary.lasPointFormat  = p.las_point_format;
    summary.storeSourceIndex = storeIdx && summary.schema != OocAttrSchema::None;
    for (int k = 0; k < 3; ++k) summary.origin[k] = p.origin[k];

    bbox = BboxInfo{};
    for (int k = 0; k < 3; ++k) { bbox.bmin[k] = p.bbox_min[k]; bbox.bmax[k] = p.bbox_max[k]; }
    bbox.estimatedPoints = p.estimated_points;
    bbox.valid           = p.bbox_valid != 0;
    return true;
#else
    (void)path; (void)summary; (void)bbox;
    if (error) *error = "The Rust importer is not compiled into this build";
    return false;
#endif
}

#ifdef HAVE_RUST_IMPORTER
namespace {
void fillParams(OocRsImportParams& p, const OocBuildParams& params, bool storeSourceIndex,
                Mode mode, CallbackState& st)
{
    p.internal_max       = params.internalMax;
    p.leaf_max           = params.leafMax;
    p.max_level          = params.maxLevel;
    p.store_source_index = storeSourceIndex ? 1 : 0;
    p.mode               = static_cast<int32_t>(mode);
    p.threads            = builderThreads();
    p.file_limit         = pieceFileLimit();
    p.available_memory   = CloudReader::availableSystemMemoryBytes();
    p.reclaimable_memory = CloudReader::reclaimableSystemMemoryBytes();
    p.user               = &st;
    p.progress           = &onProgress;
    p.log                = &onLog;
    p.phase              = &onPhase;
}

void copyResult(const OocRsImportResult& r, Result* result)
{
    if (!result) return;
    result->points    = r.points;
    result->nodes     = r.nodes;
    result->fileBytes = r.file_bytes;
    result->streaming = r.streaming != 0;
}
} // namespace
#endif

bool importFile(const QString& src, const QString& dst,
                const OocBuildParams& params, bool storeSourceIndex,
                Mode mode, const ProgressFn& progress,
                BuildMetrics* metrics, Result* result, QString* error,
                const PhaseFn& phase)
{
#ifdef HAVE_RUST_IMPORTER
    const QByteArray srcUtf8 = src.toUtf8();
    const QByteArray dstUtf8 = dst.toUtf8();

    CallbackState st;
    st.progress = &progress;
    st.phaseFn  = &phase;
    st.metrics  = metrics;

    OocRsImportParams p{};
    p.src_path = srcUtf8.constData();
    p.dst_path = dstUtf8.constData();
    fillParams(p, params, storeSourceIndex, mode, st);

    qInfo().noquote() << "Importing with the Rust importer (" + version() + ")";
    OocRsImportResult r{};
    if (ooc_rs_import(&p, &r) == 0) {
        if (error) *error = QString::fromUtf8(r.error);
        return false;
    }
    copyResult(r, result);
    return true;
#else
    (void)src; (void)dst; (void)params; (void)storeSourceIndex; (void)mode;
    (void)progress; (void)metrics; (void)result; (void)phase;
    if (error) *error = "The Rust importer is not compiled into this build";
    return false;
#endif
}

bool probeMerge(const QStringList& paths, bool storeSourceIndex,
                MergeProbe& out, QString* error,
                const std::function<void(int done, int total)>& onFile)
{
    out = MergeProbe{};
    if (paths.isEmpty()) {
        if (error) *error = "No files to merge";
        return false;
    }
    if (paths.size() > kOocMaxSources) {
        if (error) *error = QString("Too many files: %1 (a merged file holds at most %2)")
                                .arg(paths.size()).arg(kOocMaxSources);
        return false;
    }
    const bool oocMerge = QFileInfo(paths.first()).suffix().compare("ooc", Qt::CaseInsensitive) == 0;
    if (oocMerge) {
        uint32_t longest = 0;
        size_t sourceCount = 0;
        for (const QString& path : paths) {
            if (QFileInfo(path).suffix().compare("ooc", Qt::CaseInsensitive) != 0) {
                if (error) *error = "OOC files cannot be mixed with LAS/E57 files in a merge";
                return false;
            }
            OocCloud cloud;
            if (!cloud.load(path)) {
                if (error) *error = QString("Cannot open OOC file: %1").arg(path);
                return false;
            }
            if (cloud.attrSchema() == OocAttrSchema::Multi) {
                sourceCount += cloud.sources().size();
                for (const auto& source : cloud.sources())
                    longest = std::max(longest, source.attrStride);
            } else {
                ++sourceCount;
                const uint32_t indexBytes = cloud.hasAttributes() && cloud.hasSourceIndex() ? 8u : 0u;
                if (cloud.attrStride() < indexBytes) {
                    if (error) *error = QString("Invalid attribute stride: %1").arg(path);
                    return false;
                }
                longest = std::max(longest, cloud.attrStride() - indexBytes);
            }
            out.combined.storeSourceIndex |= cloud.hasSourceIndex();
            if (cloud.totalPoints() > static_cast<uint64_t>(INT64_MAX - out.estimatedPoints)) {
                if (error) *error = "Too many points to merge";
                return false;
            }
            out.estimatedPoints += static_cast<int64_t>(cloud.totalPoints());
            if (onFile) onFile(static_cast<int>(out.sources.size()) + 1, paths.size());
            out.sources.emplace_back();
        }
        if (sourceCount > kOocMaxSources) {
            if (error) *error = QString("Too many sources: %1 (maximum %2)")
                                    .arg(sourceCount).arg(kOocMaxSources);
            return false;
        }
        out.combined.format = OocSourceFormat::Multi;
        out.combined.schema = OocAttrSchema::Multi;
        out.combined.attrStride = kOocMultiRecordHeader + ((longest + 7u) & ~7u);
        return true;
    }
    for (const QString& path : paths) {
        if (!handles(path)) {
            if (error) *error = QString("%1: only .las and .e57 files can be merged")
                                    .arg(QFileInfo(path).fileName());
            return false;
        }
    }

    // One worker per file, up to the core count; each probe is independent.
    const int n = paths.size();
    std::vector<OocSourceInfo> infos(n);
    std::vector<BboxInfo>      boxes(n);
    std::vector<QString>       errors(n);
    std::vector<char>          good(n, 0);
    std::atomic<int> next{0}, done{0};
    const int workers = std::max(1, std::min<int>(n, static_cast<int>(std::thread::hardware_concurrency())));
    std::vector<std::thread> pool;
    for (int w = 0; w < workers; ++w)
        pool.emplace_back([&] {
            for (int i; (i = next.fetch_add(1)) < n; ) {
                infos[i].storeSourceIndex = storeSourceIndex;
                good[i] = probe(paths[i], infos[i], boxes[i], &errors[i]) ? 1 : 0;
                if (onFile) onFile(++done, n);
            }
        });
    for (std::thread& t : pool) t.join();

    uint32_t longest = 0;
    for (int i = 0; i < n; ++i) {
        if (!good[i]) {
            if (error) *error = QFileInfo(paths[i]).fileName() + ": " + errors[i];
            return false;
        }
        if (infos[i].schema != OocAttrSchema::None) longest = std::max(longest, infos[i].attrStride);
        out.estimatedPoints += std::max<int64_t>(0, boxes[i].estimatedPoints);
        out.sources.push_back(std::move(infos[i]));
        out.bboxes.push_back(boxes[i]);
    }
    // Same layout rule as merge.rs (multi_layout).
    OocSourceInfo& c   = out.combined;
    c.format           = OocSourceFormat::Multi;
    c.schema           = OocAttrSchema::Multi;
    c.attrStride       = kOocMultiRecordHeader + ((longest + 7u) & ~7u);
    c.storeSourceIndex = storeSourceIndex;
    return true;
}

bool mergeFiles(const QStringList& srcs, const QString& dst,
                const OocBuildParams& params, bool storeSourceIndex,
                Mode mode, const ProgressFn& progress,
                BuildMetrics* metrics, Result* result, QString* error,
                const PhaseFn& phase)
{
#ifdef HAVE_RUST_IMPORTER
    std::vector<QByteArray>  utf8;
    std::vector<const char*> ptrs;
    utf8.reserve(static_cast<size_t>(srcs.size()));
    for (const QString& s : srcs) utf8.push_back(s.toUtf8());
    for (const QByteArray& b : utf8) ptrs.push_back(b.constData());
    const QByteArray dstUtf8 = dst.toUtf8();

    CallbackState st;
    st.progress = &progress;
    st.phaseFn  = &phase;
    st.metrics  = metrics;

    OocRsImportParams p{};
    p.src_path = nullptr;
    p.dst_path = dstUtf8.constData();
    fillParams(p, params, storeSourceIndex, mode, st);

    qInfo().noquote() << QString("Merging %1 file(s) with the Rust importer (%2)")
                             .arg(srcs.size()).arg(version());
    OocRsImportResult r{};
    if (ooc_rs_merge(ptrs.data(), static_cast<int32_t>(ptrs.size()), &p, &r) == 0) {
        if (error) *error = QString::fromUtf8(r.error);
        return false;
    }
    copyResult(r, result);
    return true;
#else
    (void)srcs; (void)dst; (void)params; (void)storeSourceIndex; (void)mode;
    (void)progress; (void)metrics; (void)result; (void)phase;
    if (error) *error = "The Rust importer is not compiled into this build";
    return false;
#endif
}

bool appendHandles(const QString& path)
{
    return handles(path) || QFileInfo(path).suffix().toLower() == "ooc";
}

bool appendFiles(const QString& target, const QStringList& srcs, const QString& output,
                 const ProgressFn& progress, AppendResult* result, QString* error,
                 const PhaseFn& phase, const double* transform16)
{
#ifdef HAVE_RUST_IMPORTER
    std::vector<QByteArray>  utf8;
    std::vector<const char*> ptrs;
    utf8.reserve(static_cast<size_t>(srcs.size()));
    for (const QString& s : srcs) utf8.push_back(s.toUtf8());
    for (const QByteArray& b : utf8) ptrs.push_back(b.constData());
    const QByteArray targetUtf8 = target.toUtf8();
    const QByteArray outUtf8    = output.toUtf8();

    CallbackState st;
    st.progress = &progress;
    st.phaseFn  = &phase;

    OocRsImportParams p{};
    p.src_path = nullptr;
    p.dst_path = output.isEmpty() ? nullptr : outUtf8.constData();
    fillParams(p, OocBuildParams{}, false, Mode::Auto, st);

    qInfo().noquote() << QString("Adding %1 file(s) to %2 with the Rust importer (%3)")
                             .arg(srcs.size()).arg(QFileInfo(target).fileName(), version());
    OocRsAppendResult r{};
    if (ooc_rs_append(targetUtf8.constData(), ptrs.data(), static_cast<int32_t>(ptrs.size()),
                      &p, transform16, &r) == 0) {
        if (error) *error = QString::fromUtf8(r.error);
        return false;
    }
    if (result) {
        result->pointsAdded    = r.points_added;
        result->pointsTotal    = r.points_total;
        result->nodesTotal     = r.nodes_total;
        result->nodesRewritten = r.nodes_rewritten;
        result->nodesAdded     = r.nodes_added;
        result->fileBytes      = r.file_bytes;
        result->deadBytes      = r.dead_bytes;
        result->obsoleteBytes  = r.obsolete_bytes;
        result->sourcesTotal   = r.sources_total;
        result->maskCarried    = r.mask_carried != 0;
    }
    return true;
#else
    (void)target; (void)srcs; (void)output; (void)progress; (void)result; (void)phase; (void)transform16;
    if (error) *error = "The Rust importer is not compiled into this build";
    return false;
#endif
}

bool compactFile(const QString& path, bool dryRun, CompactResult* result, QString* error,
                 const PhaseFn& phase)
{
#ifdef HAVE_RUST_IMPORTER
    const QByteArray pathUtf8 = path.toUtf8();
    const ProgressFn noProgress;
    CallbackState st;
    st.progress = &noProgress;
    st.phaseFn  = &phase;
    OocRsImportParams p{};
    fillParams(p, OocBuildParams{}, false, Mode::Auto, st);

    OocRsCompactResult r{};
    if (ooc_rs_compact(pathUtf8.constData(), dryRun ? 1 : 0, &p, &r) == 0) {
        if (error) *error = QString::fromUtf8(r.error);
        return false;
    }
    if (result) {
        result->bytesBefore  = r.bytes_before;
        result->bytesAfter   = r.bytes_after;
        result->movedBytes   = r.moved_bytes;
        result->unusedBefore = r.unused_before;
        result->unusedAfter  = r.unused_after;
        result->version      = r.version;
    }
    return true;
#else
    (void)path; (void)dryRun; (void)result; (void)phase;
    if (error) *error = "The Rust importer is not compiled into this build";
    return false;
#endif
}

} // namespace RustImporter
