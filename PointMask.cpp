#include "PointMask.h"
#include <QFile>
#include <QDebug>
#include <algorithm>
#include <cstring>
#include <filesystem>

static constexpr uint32_t kMaskMagic   = 0x4D534B31; // 'MSK1'
static constexpr uint32_t kMaskVersion = 1;

PointMask::~PointMask()
{
    waitForSave();
}

// ── init ──────────────────────────────────────────────────────────────────────

void PointMask::init(const ICloudSource& cloud)
{
    const int n = cloud.nodeCount();
    ptCount_.resize(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i)
        ptCount_[static_cast<size_t>(i)] = cloud.node(i).pointCount;
    reset();
}

void PointMask::reset()
{
    data_.assign(ptCount_.size(), FlagsPtr{});
    hidden_.assign(ptCount_.size(), 0u);
    flaggedNodes_ = 0;
    labels_ = {};
}

// ── internal helpers ──────────────────────────────────────────────────────────

PointMask::Flags& PointMask::writable(int nodeIdx)
{
    FlagsPtr& p = data_[static_cast<size_t>(nodeIdx)];
    if (!p) {
        p = std::make_shared<Flags>(ptCount_[static_cast<size_t>(nodeIdx)], uint8_t{0});
        ++flaggedNodes_;
    } else if (p.use_count() > 1) {
        // A background save still reads this array: leave it that copy and
        // edit a private one. (use_count() can only DROP concurrently, when
        // the saver lets go, so a stale read costs one clone, never a race.)
        p = std::make_shared<Flags>(*p);
    }
    return *p;
}

void PointMask::dropNode(int nodeIdx)
{
    FlagsPtr& p = data_[static_cast<size_t>(nodeIdx)];
    if (!p) return;
    p.reset();
    hidden_[static_cast<size_t>(nodeIdx)] = 0;
    --flaggedNodes_;
}

// ── per-point access ──────────────────────────────────────────────────────────

uint8_t PointMask::getFlag(int nodeIdx, uint32_t ptIdx) const
{
    const uint8_t* f = nodeFlags(nodeIdx);
    return (f && ptIdx < ptCount_[static_cast<size_t>(nodeIdx)]) ? f[ptIdx] : uint8_t{0};
}

// ── bulk operations ───────────────────────────────────────────────────────────

void PointMask::applyFlags(const SelectionResult& sel, uint8_t orMask)
{
    if (orMask == 0) return;
    // A new label replaces the old one instead of being OR-ed into its bits.
    const uint8_t keep = (orMask & kFlagHasLabel) ? uint8_t(~kFlagLabelBits) : uint8_t{0xFF};
    const bool    hides = (orMask & kFlagHidden) != 0;

    for (const auto& [nodeIdx, indices] : sel.byNode) {
        if (nodeIdx < 0 || nodeIdx >= static_cast<int>(data_.size()) || indices.empty())
            continue;
        Flags& v = writable(nodeIdx);
        const size_t n = v.size();
        uint32_t newlyHidden = 0;
        for (uint32_t i : indices) {
            if (i >= n) continue;      // selection from a different node layout
            const uint8_t before = v[i];
            v[i] = static_cast<uint8_t>((before & keep) | orMask);
            if (hides && !(before & kFlagHidden)) ++newlyHidden;
        }
        hidden_[static_cast<size_t>(nodeIdx)] += newlyHidden;
    }
}

void PointMask::clearFlags(const SelectionResult& sel, uint8_t andMask)
{
    const bool unhides = (andMask & kFlagHidden) == 0;

    for (const auto& [nodeIdx, indices] : sel.byNode) {
        if (nodeIdx < 0 || nodeIdx >= static_cast<int>(data_.size())) continue;
        if (!data_[static_cast<size_t>(nodeIdx)]) continue;
        Flags& v = writable(nodeIdx);
        const size_t n = v.size();
        uint32_t shown = 0;
        for (uint32_t i : indices) {
            if (i >= n) continue;
            if (unhides && (v[i] & kFlagHidden)) ++shown;
            v[i] &= andMask;
        }
        hidden_[static_cast<size_t>(nodeIdx)] -= shown;

        // If all flags for this node are now zero, release its storage.
        const bool anySet = std::any_of(v.begin(), v.end(),
                                        [](uint8_t b) { return b != 0; });
        if (!anySet) dropNode(nodeIdx);
    }
}

void PointMask::clearAll()
{
    reset();
}

int PointMask::nextFreeLabel() const
{
    for (int i = 0; i < kMaxLabels; ++i)
        if (labels_[static_cast<size_t>(i)].name[0] == '\0') return i;
    return -1;
}

int PointMask::findLabel(const QString& name) const
{
    const QByteArray want = name.toUtf8().left(static_cast<int>(sizeof(LabelDef::name)) - 1);
    if (want.isEmpty()) return -1;
    for (int i = 0; i < kMaxLabels; ++i) {
        const char* have = labels_[static_cast<size_t>(i)].name;
        if (have[0] != '\0' && want == QByteArray(have, static_cast<int>(
                                            strnlen(have, sizeof(LabelDef::name)))))
            return i;
    }
    return -1;
}

// ── persistence ───────────────────────────────────────────────────────────────
//
//   File format (little-endian):
//     uint32_t magic          ('MSK1')
//     uint32_t version        (1)
//     uint32_t nodeCount
//     uint32_t numNonEmpty    (nodes with ≥1 flag)
//     LabelDef[64]            (2304 bytes)
//     for each non-empty node:
//       int32_t  nodeIdx
//       uint32_t count        (= node.pointCount)
//       uint8_t  flags[count]

PointMask::Snapshot PointMask::snapshot() const
{
    Snapshot s;
    s.nodeCount = static_cast<uint32_t>(ptCount_.size());
    s.labels    = labels_;
    s.nodes.reserve(flaggedNodes_);
    for (size_t i = 0; i < data_.size(); ++i)
        if (data_[i] && !data_[i]->empty())
            s.nodes.emplace_back(static_cast<int32_t>(i), data_[i]);
    return s;
}

bool PointMask::writeSnapshot(const QString& path, const Snapshot& s)
{
    // Written next to the destination and renamed over it: the sidecar holds
    // the user's classification work, and truncating it in place would lose
    // all of it to a crash (or a full disk) half way through the rewrite.
    const QString tmpPath = path + ".tmp";
    {
        QFile f(tmpPath);
        if (!f.open(QIODevice::WriteOnly | QIODevice::Truncate)) return false;

        const uint32_t magic = kMaskMagic;
        const uint32_t ver   = kMaskVersion;
        const uint32_t nc    = s.nodeCount;
        const uint32_t ne    = static_cast<uint32_t>(s.nodes.size());

        bool ok = true;
        auto put = [&](const void* p, qint64 n) {
            ok = ok && f.write(static_cast<const char*>(p), n) == n;
        };
        put(&magic, 4);
        put(&ver,   4);
        put(&nc,    4);
        put(&ne,    4);
        put(s.labels.data(), static_cast<qint64>(sizeof(s.labels)));

        for (const auto& [idx, v] : s.nodes) {
            const int32_t  ni  = idx;
            const uint32_t cnt = static_cast<uint32_t>(v->size());
            put(&ni,  4);
            put(&cnt, 4);
            put(v->data(), static_cast<qint64>(cnt));
            if (!ok) break;
        }
        ok = ok && f.flush();
        f.close();
        if (!ok || f.error() != QFile::NoError) {
            QFile::remove(tmpPath);
            return false;
        }
    }

    std::error_code ec;
    std::filesystem::rename(std::filesystem::path(tmpPath.toStdU16String()),
                            std::filesystem::path(path.toStdU16String()), ec);
    if (ec) {
        QFile::remove(tmpPath);
        return false;
    }
    return true;
}

bool PointMask::save(const QString& path) const
{
    return writeSnapshot(path, snapshot());
}

void PointMask::saveAsync(const QString& path)
{
    Snapshot s = snapshot();          // cheap: shares the per-node arrays

    std::unique_lock<std::mutex> lk(saveMx_);
    pending_     = std::move(s);
    pendingPath_ = path;
    havePending_ = true;
    if (saving_) return;              // the running saver picks it up next

    // The previous saver (if any) has already left its loop: joining it here
    // cannot block on the mutex we hold.
    if (saver_.joinable()) saver_.join();
    saving_ = true;
    saver_  = std::thread([this] { saverLoop(); });
}

void PointMask::saverLoop()
{
    for (;;) {
        Snapshot s;
        QString  path;
        {
            std::lock_guard<std::mutex> lk(saveMx_);
            if (!havePending_) {
                saving_ = false;
                saveCv_.notify_all();
                return;
            }
            s            = std::move(pending_);
            path         = pendingPath_;
            pending_     = Snapshot{};
            havePending_ = false;
        }
        const bool ok = writeSnapshot(path, s);
        {
            std::lock_guard<std::mutex> lk(saveMx_);
            lastSaveOk_ = ok;
        }
        if (!ok)
            qWarning() << "PointMask: could not write" << path;
        // `s` — and with it the saver's references to the flag arrays — is
        // released here, before the next iteration takes the lock.
    }
}

bool PointMask::waitForSave()
{
    std::unique_lock<std::mutex> lk(saveMx_);
    saveCv_.wait(lk, [this] { return !saving_; });
    if (saver_.joinable()) saver_.join();
    return lastSaveOk_;
}

bool PointMask::load(const QString& path)
{
    // Whatever happens below, never keep a half-read mask: a partial load
    // would silently show some of the saved classification and not the rest.
    waitForSave();
    lastSaveOk_ = true;
    reset();

    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) return false;

    std::array<LabelDef, kMaxLabels> labels{};
    uint32_t magic, ver, nc, ne;
    if (f.read(reinterpret_cast<char*>(&magic), 4) != 4) return false;
    if (f.read(reinterpret_cast<char*>(&ver),   4) != 4) return false;
    if (magic != kMaskMagic || ver != kMaskVersion)      return false;
    if (f.read(reinterpret_cast<char*>(&nc), 4) != 4)   return false;
    if (f.read(reinterpret_cast<char*>(&ne), 4) != 4)   return false;
    if (f.read(reinterpret_cast<char*>(labels.data()),
               sizeof(labels)) != sizeof(labels))        return false;

    // ptCount_ must already be populated via init().
    if (static_cast<uint32_t>(ptCount_.size()) != nc) return false;

    auto fail = [this] { reset(); return false; };

    for (uint32_t e = 0; e < ne; ++e) {
        int32_t ni; uint32_t cnt;
        if (f.read(reinterpret_cast<char*>(&ni),  4) != 4) return fail();
        if (f.read(reinterpret_cast<char*>(&cnt), 4) != 4) return fail();
        if (ni < 0 || ni >= static_cast<int32_t>(nc))      return fail();
        // The renderer indexes these flags by point index up to the node's
        // point count: an array of any other length (a sidecar left over from
        // a previous import of the same file name) would be read out of bounds.
        if (cnt != ptCount_[static_cast<size_t>(ni)])      return fail();
        if (data_[static_cast<size_t>(ni)])                return fail();   // duplicate entry

        auto v = std::make_shared<Flags>(cnt);
        if (f.read(reinterpret_cast<char*>(v->data()),
                   static_cast<qint64>(cnt)) != static_cast<qint64>(cnt))
            return fail();

        uint32_t hid = 0;
        bool     any = false;
        for (uint8_t b : *v) { hid += (b & kFlagHidden); any = any || b != 0; }
        if (!any) continue;            // all-zero block: same as no flags
        hidden_[static_cast<size_t>(ni)] = hid;
        data_[static_cast<size_t>(ni)]   = std::move(v);
        ++flaggedNodes_;
    }
    labels_ = labels;
    return true;
}
