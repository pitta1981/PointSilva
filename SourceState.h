#pragma once
#include "ICloudSource.h"
#include "LassoSelector.h"   // SelectionResult
#include <QColor>
#include <QObject>
#include <QString>
#include <array>
#include <cstdint>
#include <vector>

// ─────────────────────────────────────────────────────────────────────────────
//  Per-source view state of a multi-source cloud
// ─────────────────────────────────────────────────────────────────────────────
//
//   A file merged from several scans carries each point's source id in
//   Point3f::pad. The user can give every source
//     • a colour     — used by the "Source file" colour mode,
//     • a visibility — a hidden source is neither drawn nor selectable,
//                      i.e. the work goes on only with the sources that are on,
//     • a lock       — a locked source can be seen and inspected but never
//                      modified (hide / label / clear), a guard for the edits
//                      the viewer will grow.
//
//   SourceMask is the plain-value snapshot of the two flag sets. Render and
//   worker threads take a copy instead of sharing the (UI-thread) SourceState.

struct SourceMask {
    using Bits = std::array<uint64_t, 4>;   // 256 ids: Point3f::pad is a byte
    Bits visible{ ~0ull, ~0ull, ~0ull, ~0ull };
    Bits locked{};

    static bool test(const Bits& b, uint8_t id) { return (b[id >> 6] >> (id & 63)) & 1u; }
    static void set(Bits& b, uint8_t id, bool on) {
        const uint64_t m = 1ull << (id & 63);
        if (on) b[id >> 6] |= m; else b[id >> 6] &= ~m;
    }

    bool isVisible(uint8_t id) const { return test(visible, id); }
    bool isLocked (uint8_t id) const { return test(locked,  id); }

    bool anyHidden() const {
        for (uint64_t w : visible) if (w != ~0ull) return true;
        return false;
    }
    bool anyLocked() const {
        for (uint64_t w : locked) if (w) return true;
        return false;
    }

    // Ids that are NOT visible, as a bit set (what restrictSelection() drops).
    Bits hiddenSet() const {
        Bits h;
        for (size_t i = 0; i < h.size(); ++i) h[i] = ~visible[i];
        return h;
    }
};

class SourceState : public QObject {
    Q_OBJECT
public:
    struct Entry {
        int     id = 0;
        QString name;
        QColor  color;
        bool    visible = true;
        bool    locked  = false;
    };

    explicit SourceState(QObject* parent = nullptr) : QObject(parent) {}

    // Default colours are the ones the attribute-based "Source file" mode has
    // always used, so nothing changes until the user picks another.
    void addSource(int id, const QString& name);

    int          count() const { return static_cast<int>(entries_.size()); }
    const Entry& entry(int i) const { return entries_[static_cast<size_t>(i)]; }
    const std::vector<Entry>& entries() const { return entries_; }

    void setVisible(int i, bool on);
    void setLocked (int i, bool on);
    void setColor  (int i, const QColor& c);
    void setAllVisible(bool on);

    int  visibleCount() const;
    SourceMask mask() const;
    // id → rgb, for the render path (unknown ids: grey).
    std::array<std::array<uint8_t, 3>, 256> palette() const;

    // JSON sidecar next to the cloud. Entries are matched by id AND file
    // name, so a sidecar from a different merge is ignored.
    bool load(const QString& path);
    bool save(const QString& path) const;

signals:
    void colorsChanged();
    void visibilityChanged();
    void lockChanged();
    void changed();          // any of the above, once per user action

private:
    std::vector<Entry> entries_;
};

// Removes from `sel` every point whose source id is in `drop`, and the nodes
// left empty. Returns the number of points removed. Reads Point3f::pad of the
// nodes the selection touches, never the whole cloud.
uint64_t restrictSelection(const ICloudSource& cloud, SelectionResult& sel,
                           const SourceMask::Bits& drop);
