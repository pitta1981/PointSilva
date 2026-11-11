#pragma once
#include <QString>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <thread>
#include <vector>

// ── BuildMetrics ─────────────────────────────────────────────────────────────
//   Wall-clock time and peak resident memory of each phase of a conversion.
//
//   Phases are a flat sequence: phase("x") closes the phase that is open (if
//   any) and opens "x", finish() closes the last one. There is no nesting, so
//   a phase boundary is a single call placed at a serial point of the builder.
//
//   Peak memory is SAMPLED, not read from the kernel: a background thread reads
//   the process RSS every `sampleIntervalMs` and folds it into the open phase.
//   The kernel only exposes one process-wide high-water mark (getrusage), which
//   cannot say WHICH phase set it. Each phase is also sampled synchronously at
//   its start and end, so even a phase shorter than the interval has a value.
//   A spike shorter than the interval can still be missed inside a phase;
//   processPeakRssBytes() is the exact whole-process figure to cross-check
//   against — the per-phase peaks should not exceed it by more than noise.
//
//   RSS is resident memory, so file pages that are mmap'd for reading count
//   while they are resident; the output is written with pwrite and does not.
class BuildMetrics
{
public:
    struct Phase {
        QString name;
        double  seconds  = 0.0;
        int64_t rssStart = -1;   // bytes; -1 when the platform query failed
        int64_t rssEnd   = -1;
        int64_t rssPeak  = -1;
    };

    explicit BuildMetrics(int sampleIntervalMs = 10);
    ~BuildMetrics();
    BuildMetrics(const BuildMetrics&)            = delete;
    BuildMetrics& operator=(const BuildMetrics&) = delete;

    void phase(const QString& name);
    void finish();

    // Null-safe, so call sites in the builder need no `if (metrics_)`.
    static void mark(BuildMetrics* m, const char* name) {
        if (m) m->phase(QString::fromLatin1(name));
    }

    std::vector<Phase> phases() const;
    double  totalSeconds() const;     // sum of the closed phases
    int64_t peakRssBytes() const;     // max over all closed phases

    // Fixed-width table, one row per phase plus a total, ready to print.
    QString report() const;

    // Resident set size right now / highest the process has ever reached.
    // -1 when unavailable on this platform.
    static int64_t currentRssBytes();
    static int64_t processPeakRssBytes();

private:
    void closeLocked(int64_t rssNow);
    void samplerLoop();

    mutable std::mutex      mu_;
    std::condition_variable cv_;
    bool                    stop_ = false;
    bool                    open_ = false;
    Phase                   cur_;
    std::chrono::steady_clock::time_point curT0_;
    std::vector<Phase>      done_;
    int                     intervalMs_;
    std::thread             sampler_;
};
