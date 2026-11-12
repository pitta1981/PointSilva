// PointMask behaviour checks: counts, label replacement, persistence
// (sync + background), rejection of mismatched sidecars.
#include "ICloudSource.h"
#include "PointMask.h"
#include <QCoreApplication>
#include <QFile>
#include <QElapsedTimer>
#include <cstdio>
#include <cstring>
#include <random>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { ++fails; std::printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)

static uint32_t countHidden(const PointMask& m, int node, uint32_t n) {
    uint32_t h = 0; const uint8_t* f = m.nodeFlags(node);
    if (f) for (uint32_t i = 0; i < n; ++i) h += (f[i] & kFlagHidden);
    return h;
}
static bool sameFlags(const PointMask& a, const PointMask& b, const ICloudSource& c) {
    for (int n = 0; n < c.nodeCount(); ++n) {
        const uint8_t* fa = a.nodeFlags(n); const uint8_t* fb = b.nodeFlags(n);
        if (!fa != !fb) return false;
        if (fa && std::memcmp(fa, fb, c.node(n).pointCount) != 0) return false;
        if (a.hiddenCount(n) != b.hiddenCount(n)) return false;
    }
    return true;
}

int main(int argc, char** argv)
{
    QCoreApplication app(argc, argv);
    QString err;
    auto cloud = openCloudSource(argv[1], &err);
    if (!cloud) return 1;
    const QString path = QString(argv[2]) + "/mask.ooc1mask";
    QFile::remove(path);

    PointMask m; m.init(*cloud);
    CHECK(m.isEmpty());
    CHECK(!m.load(path));                 // missing file
    CHECK(m.isEmpty());

    // Pick a few nodes with points.
    std::vector<int> nodes;
    for (int n = 0; n < cloud->nodeCount() && nodes.size() < 40; ++n)
        if (cloud->node(n).pointCount > 100) nodes.push_back(n);

    std::mt19937 rng(3);
    SelectionResult a, b;
    for (int n : nodes) {
        const uint32_t c = cloud->node(n).pointCount;
        for (uint32_t i = 0; i < c; i += 2) a.byNode[n].push_back(i);
        for (uint32_t i = 0; i < c; i += 3) b.byNode[n].push_back(i);
    }

    // Label 5 on set a, then label 9 on set b: the overlap must read 9, not 5|9.
    m.applyFlags(a, makeLabel(5));
    m.applyFlags(b, makeLabel(9));
    for (int n : nodes) {
        const uint8_t* f = m.nodeFlags(n);
        CHECK(f != nullptr);
        const uint32_t c = cloud->node(n).pointCount;
        bool ok = true;
        for (uint32_t i = 0; i < c && ok; ++i) {
            const bool inA = i % 2 == 0, inB = i % 3 == 0;
            const uint8_t want = inB ? makeLabel(9) : inA ? makeLabel(5) : 0;
            ok = f[i] == want;
        }
        CHECK(ok);
        CHECK(m.hiddenCount(n) == 0);
    }

    // Hide set a (twice: the second must not double count); labels survive.
    m.applyFlags(a, kFlagHidden);
    m.applyFlags(a, kFlagHidden);
    for (int n : nodes) {
        const uint32_t c = cloud->node(n).pointCount;
        CHECK(m.hiddenCount(n) == countHidden(m, n, c));
        CHECK(m.hiddenCount(n) == (c + 1) / 2);
        CHECK(flagLabelId(m.nodeFlags(n)[0]) == 9 && (m.nodeFlags(n)[0] & kFlagHidden));
    }
    // Relabel hidden points: stays hidden.
    m.applyFlags(a, makeLabel(2));
    for (int n : nodes) {
        CHECK((m.nodeFlags(n)[0] & kFlagHidden) && flagLabelId(m.nodeFlags(n)[0]) == 2);
        CHECK(m.hiddenCount(n) == (cloud->node(n).pointCount + 1) / 2);
    }

    // Out-of-range indices and unknown nodes are ignored, not written.
    { SelectionResult bad; bad.byNode[nodes[0]] = { 0xFFFFFFF0u }; bad.byNode[-3] = { 1 };
      bad.byNode[cloud->nodeCount() + 5] = { 1 }; m.applyFlags(bad, kFlagHidden); }
    CHECK(m.hiddenCount(nodes[0]) == (cloud->node(nodes[0]).pointCount + 1) / 2);

    // Unhide set b (clearFlags), counts follow.
    m.clearFlags(b, static_cast<uint8_t>(~kFlagHidden));
    for (int n : nodes)
        CHECK(m.hiddenCount(n) == countHidden(m, n, cloud->node(n).pointCount));

    std::strncpy(m.label(2).name, "roof", 31); m.label(2).r = 1; m.label(2).g = 2; m.label(2).b = 3;
    CHECK(m.findLabel("roof") == 2);
    CHECK(m.findLabel("Roof") == -1);
    CHECK(m.nextFreeLabel() == 0);

    // Sync save → load into a fresh mask.
    CHECK(m.save(path));
    CHECK(!QFile::exists(path + ".tmp"));
    { PointMask r; r.init(*cloud); CHECK(r.load(path)); CHECK(sameFlags(m, r, *cloud));
      CHECK(r.findLabel("roof") == 2); CHECK(!r.isEmpty()); }

    // Background save: edit right after requesting it; the file on disk must be
    // one of the two consistent states, and after waitForSave() + a final save
    // it must be the latest one.
    PointMask before; before.init(*cloud); CHECK(before.load(path));
    m.saveAsync(path);
    m.applyFlags(b, makeLabel(11));          // while the write may be in flight
    m.saveAsync(path);
    m.applyFlags(a, kFlagHidden);
    m.saveAsync(path);
    m.waitForSave();
    { PointMask r; r.init(*cloud); CHECK(r.load(path)); CHECK(sameFlags(m, r, *cloud)); }
    for (int n : nodes)
        CHECK(m.hiddenCount(n) == countHidden(m, n, cloud->node(n).pointCount));

    // Many rapid async saves while mutating.
    for (int k = 0; k < 50; ++k) {
        SelectionResult s; const int n = nodes[k % nodes.size()];
        s.byNode[n] = { uint32_t(k), uint32_t(k + 7) };
        m.applyFlags(s, (k & 1) ? kFlagHidden : makeLabel(uint8_t(k % 60)));
        m.saveAsync(path);
    }
    m.waitForSave();
    { PointMask r; r.init(*cloud); CHECK(r.load(path)); CHECK(sameFlags(m, r, *cloud)); }

    // A sidecar with a wrong per-node count must be rejected whole.
    {
        QFile f(path); f.open(QIODevice::ReadWrite);
        QByteArray all = f.readAll();
        const int hdr = 16 + 64 * 36;
        uint32_t cnt; std::memcpy(&cnt, all.constData() + hdr + 4, 4);
        cnt -= 1; std::memcpy(all.data() + hdr + 4, &cnt, 4);
        f.seek(0); f.write(all); f.close();
        PointMask r; r.init(*cloud);
        CHECK(!r.load(path)); CHECK(r.isEmpty());
        for (int n : nodes) CHECK(r.nodeFlags(n) == nullptr && r.hiddenCount(n) == 0);
    }
    // Truncated file.
    { CHECK(m.save(path)); QFile f(path); f.open(QIODevice::ReadWrite); f.resize(f.size() - 10); f.close();
      PointMask r; r.init(*cloud); CHECK(!r.load(path)); CHECK(r.isEmpty()); }

    // clearAll frees label slots.
    m.clearAll();
    CHECK(m.isEmpty()); CHECK(m.findLabel("roof") == -1); CHECK(m.nextFreeLabel() == 0);
    for (int n : nodes) CHECK(m.hiddenCount(n) == 0);

    // Timing of the save paths on a mask covering the whole cloud.
    {
        SelectionResult all;
        for (int n = 0; n < cloud->nodeCount(); ++n) {
            const uint32_t c = cloud->node(n).pointCount;
            if (c) { auto& v = all.byNode[n]; for (uint32_t i = 0; i < c; i += 4) v.push_back(i); }
        }
        m.applyFlags(all, makeLabel(1));
        QElapsedTimer t; t.start(); m.save(path); const double sync = t.nsecsElapsed() / 1e6;
        t.restart(); m.saveAsync(path); const double async = t.nsecsElapsed() / 1e6;
        m.waitForSave();
        std::printf("sidecar %.1f MB: synchronous save %.1f ms, saveAsync returns in %.2f ms\n",
                    QFile(path).size() / 1048576.0, sync, async);
    }
    QFile::remove(path);
    std::printf(fails ? "masktest: %d FAILED\n" : "masktest: all checks passed\n", fails);
    return fails ? 1 : 0;
}
