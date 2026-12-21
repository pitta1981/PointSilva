#pragma once
#include "ICloudSource.h"
#include "PointSelection.h"  // SelectionResult
#include <QString>
#include <vector>
#include <array>
#include <cstdint>
#include <memory>
#include <mutex>
#include <condition_variable>
#include <thread>

// ── Per-point flag byte layout ────────────────────────────────────────────────
//   bit 0       = hidden       (excluded from rendering)
//   bit 1       = has_label
//   bits 2..7   = label_id (0–63)
static constexpr uint8_t kFlagHidden   = 0x01;
static constexpr uint8_t kFlagHasLabel = 0x02;
static constexpr uint8_t kFlagLabelBits = 0xFE;   // has_label + label_id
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
//
//   Two things here exist purely so that a heavily classified cloud renders
//   and edits as fast as an untouched one:
//
//     • hiddenCount() is kept up to date by every flag-modifying call, so the
//       renderer knows how many points of a node are drawable without
//       scanning its flags — and can tell "labelled only" nodes (no hidden
//       point: the cheap strided path still applies) from nodes that really
//       have holes in them.
//
//     • saveAsync() writes the sidecar on a background thread from a snapshot
//       that shares the per-node arrays with the live mask (copy-on-write:
//       only a node edited while a write is in flight gets cloned). A label
//       operation on a cloud with hundreds of MB of flags therefore returns
//       at once instead of blocking the UI for the whole rewrite.
//
//   All member functions must be called from one thread (the UI thread); the
//   only cross-thread access is the saver reading its own snapshot.
class PointMask {
public:
    PointMask() = default;
    ~PointMask();                       // waits for a pending background save
    PointMask(const PointMask&)            = delete;
    PointMask& operator=(const PointMask&) = delete;

    // Must be called (once) after the cloud is loaded.
    // Reads node point-counts from metadata — no disk I/O on point data.
    void init(const ICloudSource& cloud);

    // Leaves the mask empty (as after init()) when the file is missing,
    // malformed, or was written for a different node layout.
    bool load(const QString& path);

    // Synchronous, atomic (temp file + rename): a crash mid-write leaves the
    // previous sidecar intact.
    bool save(const QString& path) const;

    // Same file, written in the background from a snapshot taken now. Calls
    // made while a write is in flight are coalesced: only the latest state is
    // written next.
    void saveAsync(const QString& path);
    bool waitForSave();                 // returns whether the last async save succeeded

    bool isReady() const { return !ptCount_.empty(); }

    // Per-point flag access
    uint8_t getFlag(int nodeIdx, uint32_t ptIdx) const;

    // Whole flag array of a node (pointCount entries), or nullptr if the node
    // has no flags. Lets hot loops do one lookup per node instead of one
    // lookup per point. Invalidated by any flag-modifying call.
    const uint8_t* nodeFlags(int nodeIdx) const {
        if (nodeIdx < 0 || nodeIdx >= static_cast<int>(data_.size())) return nullptr;
        const auto& v = data_[static_cast<size_t>(nodeIdx)];
        return (v && !v->empty()) ? v->data() : nullptr;
    }

    // Points of this node carrying kFlagHidden. O(1).
    uint32_t hiddenCount(int nodeIdx) const {
        return (nodeIdx >= 0 && nodeIdx < static_cast<int>(hidden_.size()))
            ? hidden_[static_cast<size_t>(nodeIdx)] : 0u;
    }

    // Bulk flag operations on a SelectionResult.
    // applyFlags ORs `orMask` in — except that a label REPLACES any label the
    // point already had: the id lives in bits 2..7, so OR-ing a second label
    // on top of a first one would produce a third, unrelated id.
    void applyFlags(const SelectionResult& sel, uint8_t orMask);
    void clearFlags(const SelectionResult& sel, uint8_t andMask);

    // Wipe all flags in the entire cloud, and with them the label definitions
    // nothing refers to any more (so their slots become available again).
    void clearAll();

    // True if any flag is set in this node (fast skip in LodManager)
    bool nodeHasFlags(int nodeIdx) const { return nodeFlags(nodeIdx) != nullptr; }

    // Any non-zero flag anywhere?
    bool isEmpty() const { return flaggedNodes_ == 0; }

    // Label definitions (slot 0..kMaxLabels-1)
    LabelDef&       label(int id)       { return labels_[static_cast<size_t>(id)]; }
    const LabelDef& label(int id) const { return labels_[static_cast<size_t>(id)]; }

    // First free label slot, or -1 if all 64 are named.
    int nextFreeLabel() const;

    // Slot whose name is exactly `name`, or -1.
    int findLabel(const QString& name) const;

private:
    using Flags    = std::vector<uint8_t>;
    using FlagsPtr = std::shared_ptr<Flags>;

    // Everything the writer needs, detached from the live object.
    struct Snapshot {
        uint32_t                                              nodeCount = 0;
        std::array<LabelDef, kMaxLabels>                      labels{};
        std::vector<std::pair<int32_t, std::shared_ptr<const Flags>>> nodes;
    };
    Snapshot    snapshot() const;
    static bool writeSnapshot(const QString& path, const Snapshot& s);
    void        saverLoop();

    // Flag array of a node, allocated on first use and private to this object
    // (cloned first if a background save still holds the previous one).
    Flags& writable(int nodeIdx);
    void   dropNode(int nodeIdx);
    void   reset();

    std::vector<FlagsPtr>            data_;        // per node; null = no flags
    std::vector<uint32_t>            ptCount_;     // per-node point counts
    std::vector<uint32_t>            hidden_;      // per-node kFlagHidden counts
    size_t                           flaggedNodes_ = 0;
    std::array<LabelDef, kMaxLabels> labels_{};

    // ── Background save ──────────────────────────────────────────────────────
    std::mutex              saveMx_;
    std::condition_variable saveCv_;
    std::thread             saver_;
    bool                    saving_ = false;        // saver_ is running
    bool                    lastSaveOk_ = true;
    bool                    havePending_ = false;
    Snapshot                pending_;               // latest state not yet written
    QString                 pendingPath_;
};
