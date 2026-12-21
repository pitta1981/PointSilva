#include "BuildMetrics.h"
#include <algorithm>
#include <cstdio>

#if defined(_WIN32)
#  define WIN32_LEAN_AND_MEAN
#  define NOMINMAX
#  include <windows.h>
#  include <psapi.h>
#elif defined(__APPLE__)
#  include <mach/mach.h>
#  include <sys/resource.h>
#else
#  include <sys/resource.h>
#  include <unistd.h>
#  include <cstdio>
#endif

// ── Platform queries ─────────────────────────────────────────────────────────

int64_t BuildMetrics::currentRssBytes()
{
#if defined(_WIN32)
    PROCESS_MEMORY_COUNTERS pmc{};
    if (!K32GetProcessMemoryInfo(GetCurrentProcess(), &pmc, sizeof(pmc))) return -1;
    return static_cast<int64_t>(pmc.WorkingSetSize);
#elif defined(__APPLE__)
    mach_task_basic_info info{};
    mach_msg_type_number_t count = MACH_TASK_BASIC_INFO_COUNT;
    if (task_info(mach_task_self(), MACH_TASK_BASIC_INFO,
                  reinterpret_cast<task_info_t>(&info), &count) != KERN_SUCCESS)
        return -1;
    return static_cast<int64_t>(info.resident_size);
#else
    // /proc/self/statm: "size resident shared ..." in pages.
    FILE* f = std::fopen("/proc/self/statm", "r");
    if (!f) return -1;
    long long total = 0, resident = 0;
    const int n = std::fscanf(f, "%lld %lld", &total, &resident);
    std::fclose(f);
    if (n != 2) return -1;
    return static_cast<int64_t>(resident) * sysconf(_SC_PAGESIZE);
#endif
}

int64_t BuildMetrics::processPeakRssBytes()
{
#if defined(_WIN32)
    PROCESS_MEMORY_COUNTERS pmc{};
    if (!K32GetProcessMemoryInfo(GetCurrentProcess(), &pmc, sizeof(pmc))) return -1;
    return static_cast<int64_t>(pmc.PeakWorkingSetSize);
#else
    rusage ru{};
    if (getrusage(RUSAGE_SELF, &ru) != 0) return -1;
#  if defined(__APPLE__)
    return static_cast<int64_t>(ru.ru_maxrss);          // bytes on macOS
#  else
    return static_cast<int64_t>(ru.ru_maxrss) * 1024;   // kilobytes on Linux
#  endif
#endif
}

// ── Lifetime ─────────────────────────────────────────────────────────────────

BuildMetrics::BuildMetrics(int sampleIntervalMs)
    : intervalMs_(std::max(1, sampleIntervalMs))
{
    sampler_ = std::thread([this] { samplerLoop(); });
}

BuildMetrics::~BuildMetrics()
{
    {
        std::lock_guard<std::mutex> lk(mu_);
        stop_ = true;
    }
    cv_.notify_all();
    if (sampler_.joinable()) sampler_.join();
}

void BuildMetrics::samplerLoop()
{
    std::unique_lock<std::mutex> lk(mu_);
    while (!stop_) {
        // Woken early only by the destructor; otherwise a plain timed sleep.
        cv_.wait_for(lk, std::chrono::milliseconds(intervalMs_),
                     [this] { return stop_; });
        if (stop_) break;
        if (open_) cur_.rssPeak = std::max(cur_.rssPeak, currentRssBytes());
    }
}

// ── Phases ───────────────────────────────────────────────────────────────────

void BuildMetrics::closeLocked(int64_t rssNow)
{
    if (!open_) return;
    cur_.seconds = std::chrono::duration<double>(
                       std::chrono::steady_clock::now() - curT0_).count();
    cur_.rssEnd  = rssNow;
    cur_.rssPeak = std::max(cur_.rssPeak, rssNow);
    done_.push_back(std::move(cur_));
    cur_  = Phase{};
    open_ = false;
}

void BuildMetrics::phase(const QString& name)
{
    // One sample serves as the end of the closing phase AND the start of the
    // next, so the boundary is not counted twice or lost.
    const int64_t rss = currentRssBytes();
    std::lock_guard<std::mutex> lk(mu_);
    closeLocked(rss);
    cur_.name     = name;
    cur_.rssStart = rss;
    cur_.rssPeak  = rss;
    curT0_        = std::chrono::steady_clock::now();
    open_         = true;
}

void BuildMetrics::finish()
{
    const int64_t rss = currentRssBytes();
    std::lock_guard<std::mutex> lk(mu_);
    closeLocked(rss);
}

std::vector<BuildMetrics::Phase> BuildMetrics::phases() const
{
    std::lock_guard<std::mutex> lk(mu_);
    return done_;
}

double BuildMetrics::totalSeconds() const
{
    std::lock_guard<std::mutex> lk(mu_);
    double s = 0.0;
    for (const auto& p : done_) s += p.seconds;
    return s;
}

int64_t BuildMetrics::peakRssBytes() const
{
    std::lock_guard<std::mutex> lk(mu_);
    int64_t peak = -1;
    for (const auto& p : done_) peak = std::max(peak, p.rssPeak);
    return peak;
}

// ── Report ───────────────────────────────────────────────────────────────────

static QString mib(int64_t bytes)
{
    return bytes < 0 ? QString("n/a")
                     : QString::number(bytes / (1024.0 * 1024.0), 'f', 1);
}

QString BuildMetrics::report() const
{
    const std::vector<Phase> ph = phases();
    const double total = totalSeconds();

    QString out;
    out += QString::asprintf("%-30s %9s %6s %11s %11s %11s\n",
                             "phase", "time (s)", "%", "RSS start", "RSS end", "RSS peak");
    out += QString::asprintf("%-30s %9s %6s %11s %11s %11s\n",
                             "", "", "", "(MiB)", "(MiB)", "(MiB)");
    for (const auto& p : ph) {
        out += QString::asprintf("%-30s %9.2f %5.1f%% %11s %11s %11s\n",
                                 p.name.toUtf8().constData(), p.seconds,
                                 total > 0 ? 100.0 * p.seconds / total : 0.0,
                                 mib(p.rssStart).toUtf8().constData(),
                                 mib(p.rssEnd).toUtf8().constData(),
                                 mib(p.rssPeak).toUtf8().constData());
    }
    out += QString::asprintf("%-30s %9.2f %6s %11s %11s %11s\n",
                             "total", total, "", "", "",
                             mib(peakRssBytes()).toUtf8().constData());
    out += QString("process peak RSS (kernel high-water mark): %1 MiB; "
                   "per-phase peaks sampled every %2 ms\n")
               .arg(mib(processPeakRssBytes())).arg(intervalMs_);
    return out;
}
