#include "SourceState.h"
#include "AttrColoring.h"
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSaveFile>
#include <algorithm>

void SourceState::addSource(int id, const QString& name)
{
    Entry e;
    e.id   = id;
    e.name = name;
    uint8_t r = 0, g = 0, b = 0;
    discreteFieldColor(AttrField::SourceFile, id, r, g, b);
    e.color = QColor(r, g, b);
    entries_.push_back(std::move(e));
}

void SourceState::setVisible(int i, bool on)
{
    if (i < 0 || i >= count() || entries_[static_cast<size_t>(i)].visible == on) return;
    entries_[static_cast<size_t>(i)].visible = on;
    emit visibilityChanged();
    emit changed();
}

void SourceState::setLocked(int i, bool on)
{
    if (i < 0 || i >= count() || entries_[static_cast<size_t>(i)].locked == on) return;
    entries_[static_cast<size_t>(i)].locked = on;
    emit lockChanged();
    emit changed();
}

void SourceState::setColor(int i, const QColor& c)
{
    if (i < 0 || i >= count() || !c.isValid()
        || entries_[static_cast<size_t>(i)].color == c) return;
    entries_[static_cast<size_t>(i)].color = c;
    emit colorsChanged();
    emit changed();
}

void SourceState::setAllVisible(bool on)
{
    bool any = false;
    for (auto& e : entries_) { any |= (e.visible != on); e.visible = on; }
    if (!any) return;
    emit visibilityChanged();
    emit changed();
}

int SourceState::visibleCount() const
{
    return static_cast<int>(std::count_if(entries_.begin(), entries_.end(),
                                          [](const Entry& e) { return e.visible; }));
}

SourceMask SourceState::mask() const
{
    SourceMask m;
    for (const Entry& e : entries_) {
        if (e.id < 0 || e.id > 255) continue;
        SourceMask::set(m.visible, static_cast<uint8_t>(e.id), e.visible);
        SourceMask::set(m.locked,  static_cast<uint8_t>(e.id), e.locked);
    }
    return m;
}

std::array<std::array<uint8_t, 3>, 256> SourceState::palette() const
{
    std::array<std::array<uint8_t, 3>, 256> p;
    for (auto& c : p) c = { 128, 128, 128 };
    for (const Entry& e : entries_) {
        if (e.id < 0 || e.id > 255) continue;
        p[static_cast<size_t>(e.id)] = { static_cast<uint8_t>(e.color.red()),
                                         static_cast<uint8_t>(e.color.green()),
                                         static_cast<uint8_t>(e.color.blue()) };
    }
    return p;
}

// ── Sidecar ──────────────────────────────────────────────────────────────────

bool SourceState::load(const QString& path)
{
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) return false;
    const QJsonObject root = QJsonDocument::fromJson(f.readAll()).object();
    const QJsonArray  arr  = root.value("sources").toArray();
    bool any = false;
    for (const QJsonValue& v : arr) {
        const QJsonObject o = v.toObject();
        const int id = o.value("id").toInt(-1);
        for (Entry& e : entries_) {
            if (e.id != id || e.name != o.value("name").toString()) continue;
            const QColor c(o.value("color").toString());
            if (c.isValid()) e.color = c;
            e.visible = o.value("visible").toBool(true);
            e.locked  = o.value("locked").toBool(false);
            any = true;
        }
    }
    return any;
}

bool SourceState::save(const QString& path) const
{
    QJsonArray arr;
    for (const Entry& e : entries_) {
        QJsonObject o;
        o["id"]      = e.id;
        o["name"]    = e.name;
        o["color"]   = e.color.name();
        o["visible"] = e.visible;
        o["locked"]  = e.locked;
        arr.append(o);
    }
    QSaveFile f(path);   // atomic: a crash mid-write keeps the previous file
    if (!f.open(QIODevice::WriteOnly)) return false;
    f.write(QJsonDocument(QJsonObject{ { "version", 1 }, { "sources", arr } })
                .toJson(QJsonDocument::Indented));
    return f.commit();
}

// ── restrictSelection ────────────────────────────────────────────────────────

uint64_t restrictSelection(const ICloudSource& cloud, SelectionResult& sel,
                           const SourceMask::Bits& drop)
{
    bool anything = false;
    for (uint64_t w : drop) anything |= (w != 0);
    if (!anything) return 0;

    uint64_t removed = 0;
    std::vector<Point3f> buf;
    for (auto it = sel.byNode.begin(); it != sel.byNode.end();) {
        const Point3f* pts = cloud.nodeDataView(it->first);
        uint32_t n = 0;
        if (pts) {
            n = cloud.node(it->first).pointCount;
        } else if (cloud.loadNodeData(it->first, buf) && !buf.empty()) {
            pts = buf.data();
            n   = static_cast<uint32_t>(buf.size());
        }
        auto& idx = it->second;
        if (pts) {
            const size_t before = idx.size();
            idx.erase(std::remove_if(idx.begin(), idx.end(),
                          [&](uint32_t i) { return i < n && SourceMask::test(drop, pts[i].pad); }),
                      idx.end());
            removed += before - idx.size();
        }
        it = idx.empty() ? sel.byNode.erase(it) : std::next(it);
    }
    sel.totalSelected -= std::min(sel.totalSelected, removed);
    return removed;
}
