#pragma once
#include "ICloudSource.h"
#include "LassoSelector.h"   // SelectionResult
#include <QString>
#include <vector>
#include <unordered_map>
#include <array>
#include <cstdint>

// ── Per-point flag byte layout ────────────────────────────────────────────────
//   bit 0       = hidden       (excluded from rendering)
//   bit 1       = has_label
//   bits 2..7   = label_id (0–63)
static constexpr uint8_t kFlagHidden   = 0x01;
static constexpr uint8_t kFlagHasLabel = 0x02;
inline uint8_t flagLabelId(uint8_t f)  { return (f >> 2) & 0x3Fu; }
inline uint8_t makeLabel  (uint8_t id) { return kFlagHasLabel | uint8_t(id << 2); }

static constexpr int kMaxLabels = 64;

struct LabelDef {
    char    name[32] = {};
    uint8_t r = 255, g = 200, b = 0;
    uint8_t pad = 0;
};
static_assert(sizeof(LabelDef) == 36);

// ── PointMask ─────────────────────────────────────────────────────────────────
//   Sparse per-point flag store.  Only nodes with ≥1 non-zero flag allocate
//   heap storage; the rest are zero-cost.
//
//   Persisted to a sidecar binary file (cloud.ooc1mask) so flags survive
//   across sessions without modifying the immutable OOC1 data.
//
//   Call init() once after loading the ICloudSource, then optionally load().
class PointMask {
public:
    // Must be called (once) after the cloud is loaded.
    // Reads node point-counts from metadata — no disk I/O on point data.
    void init(const ICloudSource& cloud);

    bool load(const QString& path);
    bool save(const QString& path) const;

    bool isReady() const { return !nodeHasFlags_.empty(); }

    // Per-point flag access
    uint8_t getFlag(int nodeIdx, uint32_t ptIdx) const;

    // Whole flag array of a node (pointCount entries), or nullptr if the node
    // has no flags. Lets hot loops do one lookup per node instead of one hash
    // lookup per point. Invalidated by any flag-modifying call.
    const uint8_t* nodeFlags(int nodeIdx) const;

    // Bulk flag operations on a SelectionResult
    void applyFlags(const SelectionResult& sel, uint8_t orMask);
    void clearFlags(const SelectionResult& sel, uint8_t andMask);

    // Wipe all flags in the entire cloud
    void clearAll();

    // True if any flag is set in this node (fast skip in LodManager)
    bool nodeHasFlags(int nodeIdx) const {
        return nodeIdx >= 0
            && nodeIdx < static_cast<int>(nodeHasFlags_.size())
            && nodeHasFlags_[nodeIdx];
    }

    // Any non-zero flag anywhere?
    bool isEmpty() const { return data_.empty(); }

    // Label definitions (slot 0..kMaxLabels-1)
    LabelDef&       label(int id)       { return labels_[id]; }
    const LabelDef& label(int id) const { return labels_[id]; }

    // First free label slot, or -1 if all 64 are named.
    int nextFreeLabel() const;

private:
    std::vector<uint8_t>& ensureNode(int nodeIdx);

    std::unordered_map<int, std::vector<uint8_t>> data_;       // sparse flags
    std::vector<uint32_t>                         ptCount_;    // per-node point counts
    std::vector<bool>                             nodeHasFlags_;
    std::array<LabelDef, kMaxLabels>              labels_{};
};
