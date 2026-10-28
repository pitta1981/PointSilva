#include "PointMask.h"
#include <QFile>
#include <algorithm>
#include <cstring>

static constexpr uint32_t kMaskMagic   = 0x4D534B31; // 'MSK1'
static constexpr uint32_t kMaskVersion = 1;

// ── init ──────────────────────────────────────────────────────────────────────

void PointMask::init(const ICloudSource& cloud)
{
    int n = cloud.nodeCount();
    ptCount_.resize(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i)
        ptCount_[static_cast<size_t>(i)] = cloud.node(i).pointCount;
    nodeHasFlags_.assign(static_cast<size_t>(n), false);
    data_.clear();
    labels_ = {};
}

// ── internal helpers ──────────────────────────────────────────────────────────

std::vector<uint8_t>& PointMask::ensureNode(int nodeIdx)
{
    auto it = data_.find(nodeIdx);
    if (it != data_.end()) return it->second;
    auto& v = data_[nodeIdx];
    v.assign(ptCount_[static_cast<size_t>(nodeIdx)], 0u);
    nodeHasFlags_[static_cast<size_t>(nodeIdx)] = true;
    return v;
}

// ── per-point access ──────────────────────────────────────────────────────────

uint8_t PointMask::getFlag(int nodeIdx, uint32_t ptIdx) const
{
    auto it = data_.find(nodeIdx);
    return (it != data_.end()) ? it->second[ptIdx] : 0u;
}

const uint8_t* PointMask::nodeFlags(int nodeIdx) const
{
    auto it = data_.find(nodeIdx);
    return (it != data_.end() && !it->second.empty()) ? it->second.data() : nullptr;
}

// ── bulk operations ───────────────────────────────────────────────────────────

void PointMask::applyFlags(const SelectionResult& sel, uint8_t orMask)
{
    for (auto& [nodeIdx, indices] : sel.byNode) {
        auto& v = ensureNode(nodeIdx);
        for (uint32_t i : indices) v[i] |= orMask;
    }
}

void PointMask::clearFlags(const SelectionResult& sel, uint8_t andMask)
{
    for (auto& [nodeIdx, indices] : sel.byNode) {
        auto it = data_.find(nodeIdx);
        if (it == data_.end()) continue;
        auto& v = it->second;
        for (uint32_t i : indices) v[i] &= andMask;

        // If all flags for this node are now zero, release its storage.
        bool anySet = std::any_of(v.begin(), v.end(),
                                  [](uint8_t b) { return b != 0; });
        if (!anySet) {
            data_.erase(it);
            nodeHasFlags_[static_cast<size_t>(nodeIdx)] = false;
        }
    }
}

void PointMask::clearAll()
{
    data_.clear();
    std::fill(nodeHasFlags_.begin(), nodeHasFlags_.end(), false);
}

int PointMask::nextFreeLabel() const
{
    for (int i = 0; i < kMaxLabels; ++i)
        if (labels_[i].name[0] == '\0') return i;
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

bool PointMask::save(const QString& path) const
{
    QFile f(path);
    if (!f.open(QIODevice::WriteOnly)) return false;

    std::vector<int> nonEmpty;
    nonEmpty.reserve(data_.size());
    for (auto& [idx, v] : data_)
        if (!v.empty()) nonEmpty.push_back(idx);

    const uint32_t magic = kMaskMagic;
    const uint32_t ver   = kMaskVersion;
    const uint32_t nc    = static_cast<uint32_t>(ptCount_.size());
    const uint32_t ne    = static_cast<uint32_t>(nonEmpty.size());

    f.write(reinterpret_cast<const char*>(&magic), 4);
    f.write(reinterpret_cast<const char*>(&ver),   4);
    f.write(reinterpret_cast<const char*>(&nc),    4);
    f.write(reinterpret_cast<const char*>(&ne),    4);
    f.write(reinterpret_cast<const char*>(labels_.data()), sizeof(labels_));

    for (int idx : nonEmpty) {
        const auto& v  = data_.at(idx);
        const int32_t  ni  = idx;
        const uint32_t cnt = static_cast<uint32_t>(v.size());
        f.write(reinterpret_cast<const char*>(&ni),  4);
        f.write(reinterpret_cast<const char*>(&cnt), 4);
        f.write(reinterpret_cast<const char*>(v.data()), static_cast<qint64>(cnt));
    }
    return f.flush();
}

bool PointMask::load(const QString& path)
{
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) return false;

    uint32_t magic, ver, nc, ne;
    if (f.read(reinterpret_cast<char*>(&magic), 4) != 4) return false;
    if (f.read(reinterpret_cast<char*>(&ver),   4) != 4) return false;
    if (magic != kMaskMagic || ver != kMaskVersion)      return false;
    if (f.read(reinterpret_cast<char*>(&nc), 4) != 4)   return false;
    if (f.read(reinterpret_cast<char*>(&ne), 4) != 4)   return false;
    if (f.read(reinterpret_cast<char*>(labels_.data()),
               sizeof(labels_)) != sizeof(labels_))      return false;

    // ptCount_ must already be populated via init().
    if (static_cast<uint32_t>(ptCount_.size()) != nc) return false;

    nodeHasFlags_.assign(nc, false);
    data_.clear();

    for (uint32_t e = 0; e < ne; ++e) {
        int32_t ni; uint32_t cnt;
        if (f.read(reinterpret_cast<char*>(&ni),  4) != 4) return false;
        if (f.read(reinterpret_cast<char*>(&cnt), 4) != 4) return false;
        if (ni < 0 || ni >= static_cast<int32_t>(nc))      return false;
        auto& v = data_[ni];
        v.resize(cnt);
        if (f.read(reinterpret_cast<char*>(v.data()),
                   static_cast<qint64>(cnt)) != static_cast<qint64>(cnt))
            return false;
        nodeHasFlags_[static_cast<size_t>(ni)] = true;
    }
    return true;
}
